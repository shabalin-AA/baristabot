#!/bin/bash
set -e

export LC_NUMERIC=en_US.UTF-8

source /opt/ros/humble/setup.bash
source install/setup.bash

if pgrep -f "demo.launch.py" > /dev/null; then
    echo "⚠️  MoveIt уже запущен"
else
    echo "🚀 Запуск MoveIt и RViz..."
    ros2 launch openarm_bimanual_moveit_config demo.launch.py
fi

