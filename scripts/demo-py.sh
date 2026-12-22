#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source install/setup.bash

# Проверка, что MoveIt запущен
if ! ros2 action list 2>/dev/null | grep -q move_action; then
    echo "❌ MoveIt не запущен. Запусти: ./scripts/start-rviz.sh"
    exit 1
fi

# Обработка Ctrl+C
trap 'echo -e "\n🛑 Прерывание"; exit 0' INT

echo "🤖 Запуск JS демо..."
python3 app/py/demo-move.py
