#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source install/setup.bash

# Очистка старых процессов
python3 ./config/cleanup_ros.py 2>/dev/null || true

echo "🚀 Запуск MuJoCo симуляции..."
#ros2 launch ./config/openarm_mujoco.launch.py "$@"
ros2 launch ./config/barista_scene.launch.py "$@"
