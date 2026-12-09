#!/usr/bin/env bash

# NavFailureLab isolated development shell

if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    echo "Run this script with bash, do not source it."
    return 1
fi

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

mkdir -p "$ROOT/.runtime/ros_logs" "$ROOT/.runtime/ros"

CLEAN_ENV=(
    "HOME=$HOME"
    "USER=$USER"
    "LOGNAME=$USER"
    "TERM=${TERM:-xterm-256color}"
    "PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
    "NAV_FAILURE_LAB=$ROOT"
    "HISTFILE=$ROOT/.runtime/bash_history"
)

# Preserve WSL graphical interface variables
for KEY in DISPLAY WAYLAND_DISPLAY XDG_RUNTIME_DIR XAUTHORITY PULSE_SERVER; do
    if [[ -v $KEY ]]; then
        CLEAN_ENV+=("$KEY=${!KEY}")
    fi
done

exec env -i "${CLEAN_ENV[@]}" \
    bash --noprofile --norc -c '

source /opt/ros/humble/setup.bash || exit 1

export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1

export TURTLEBOT3_MODEL=burger

export GAZEBO_MASTER_URI=http://127.0.0.1:11377
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models:/opt/ros/humble/share/turtlebot3_gazebo/models

export ROS_HOME="$NAV_FAILURE_LAB/.runtime/ros"
export ROS_LOG_DIR="$NAV_FAILURE_LAB/.runtime/ros_logs"

cd "$NAV_FAILURE_LAB" || exit 1

export PS1="(NavFailureLab) \u@\h:\w\$ "

echo "========================================"
echo " NavFailureLab Environment"
echo "========================================"
echo " ROS Distribution: $ROS_DISTRO"
echo " ROS Domain ID:    $ROS_DOMAIN_ID"
echo " Robot Model:      $TURTLEBOT3_MODEL"
echo " Gazebo Master:    $GAZEBO_MASTER_URI"
echo " Project:          $NAV_FAILURE_LAB"
echo "========================================"

exec bash --noprofile --norc -i
'
