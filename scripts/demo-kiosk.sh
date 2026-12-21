#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source install/setup.bash

# Проверка, что MoveIt запущен
if ! ros2 action list 2>/dev/null | grep -q move_action; then
    echo "❌ MoveIt не запущен. Запусти: ./scripts/start-rviz.sh"
    exit 1
fi

# Режим робота (по умолчанию moveit)
ROBOT_MODE=${ROBOT:-moveit}

# Обработка Ctrl+C
trap 'echo -e "\n🛑 Остановка киоска..."; exit 0' INT

echo "🤖 Запуск киоска (ROBOT=$ROBOT_MODE)..."
cd app/kiosk
ROBOT=$ROBOT_MODE node server.mjs
