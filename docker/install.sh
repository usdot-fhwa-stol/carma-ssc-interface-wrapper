#!/bin/bash

#  Copyright (C) 2022-2025 LEIDOS.
#
#  Licensed under the Apache License, Version 2.0 (the "License"); you may not
#  use this file except in compliance with the License. You may obtain a copy of
#  the License at
#
#  http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
#  WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
#  License for the specific language governing permissions and limitations under
#  the License.

declare -i false=0 true=1

while [[ $# -gt 0 ]]; do
      arg="$1"
      case $arg in
            -ros1|--ros1_build)
                  dir=~/workspace_ros1
                  echo "Install and build ros1 packages"
                  build_ros1_pkgs="$true"
                  build_ros2_pkgs="$false"
                  shift
                ;;
            -ros2|--ros2_build)
                  dir=~/workspace_ros2
                  echo "Install and build ros2 packages"
                  build_ros1_pkgs="$false"
                  build_ros2_pkgs="$true"
                  shift
                ;;
            *)
                shift
                ;;
      esac
done

if [[ $build_ros1_pkgs -eq 1 ]]; then
    # ROS1 build and install
    cd ~/workspace_ros1
    echo "ROS1 build"
    source /opt/ros/noetic/setup.bash
    sudo apt-get update
    sudo apt-get install -y apt-utils

    rosdep install --from-paths src --ignore-src -r -y
    sudo apt-get install ros-noetic-pacmod-msgs

    sudo apt-get install python3-catkin-pkg
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release --install-base /opt/carma/install
    # Get the exit code from the ROS1 build so we can skip the ROS2 build if the ROS1 build failed
    status=$?
    chmod -R ugo+x /opt/carma/install
    unset ROS_LANG_DISABLE

    if [[ $status -ne 0 ]]; then
        echo "ssc interface wrapper ros1 build failed."
        exit $status
    fi

    exit #Success building ros1 pkgs

elif [[ $build_ros2_pkgs -eq 1 ]]; then

    set +x
    secret=/run/secrets/GH_PAT
    if [[ ! -r "$secret" || ! -s "$secret" ]]; then
        echo "ROS2 requires a readable, nonempty GH_PAT BuildKit secret" >&2
        exit 1
    fi
    cd ~
    source /opt/ros/humble/install/setup.bash
    private_dir=$(mktemp -d /tmp/ssc-private/clone.XXXXXXXX) || exit 1
    trap 'rm -rf -- "$private_dir"' EXIT
    auth=$(printf 'x-access-token:%s' "$(<"$secret")" | base64 -w0) || exit 1
    SSC_AUTH="Authorization: Basic $auth" GIT_TERMINAL_PROMPT=0 \
        git --config-env=http.https://github.com/.extraHeader=SSC_AUTH \
        clone --quiet --depth 1 --branch develop \
        https://github.com/usdot-fhwa-stol/CARMASensitive.git "$private_dir" || exit 1
    unset auth

    sudo sh -c 'echo "deb [trusted=yes] https://s3.amazonaws.com/autonomoustuff-repo/ $(lsb_release -sc) main" > /etc/apt/sources.list.d/autonomoustuff-public.list'
    sudo apt-add-repository -y ppa:astuff/kvaser-linux
    sudo apt-get update

    # Prerequisite for kvaser-interface
    sudo apt install -y kvaser-canlib-dev kvaser-drivers-dkms

    # Install necessary dependencies for ssc-pm-lexus
    sudo apt-get install -y libas-common \
        ros-humble-automotive-autonomy-msgs \
        ros-humble-automotive-navigation-msgs \
        ros-humble-automotive-platform-msgs \
        ros-humble-pacmod3-msgs \
        ros-humble-pacmod3 \
        ros-humble-kvaser-interface \
        ros-humble-message-filters \
        apt-utils

    sudo dpkg -i "$private_dir"/ros-humble-ssc-joystick_2004.0.0-0jammy_amd64.deb || {
        echo "Failed to install ros-humble-ssc-joystick" >&2
        exit 1
    }
    sudo dpkg -i "$private_dir"/ros-humble-ssc-pm-lexus_1.1.0-0jammy_amd64.deb || {
        echo "Failed to install ros-humble-ssc-pm-lexus" >&2
        exit 1
    }

    rm -rf -- "$private_dir" || exit 1
    trap - EXIT

    # Build ssc_interface_wrapper_ros2
    cd ~/workspace_ros2
    source /opt/ros/humble/setup.bash

    colcon build --packages-up-to ssc_interface_wrapper_ros2 driver_shutdown_ros2 --build-base ./build_ssc_interface_wrapper --install-base /opt/carma/install --cmake-args -DCMAKE_BUILD_TYPE=Release

    # Get the exit code from the ROS2 build
    status=$?

    if [[ $status -ne 0 ]]; then
        echo "ssc interface wrapper ros2 build failed."
        exit $status
    fi

    exit #Success building ros2 pkgs
fi
