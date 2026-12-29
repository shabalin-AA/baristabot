#!/bin/bash
set -e

ROOT_DIR=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT_DIR"

source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash

# Проверка, что MoveIt запущен
if ! ros2 action list 2>/dev/null | grep -q move_action; then
    echo "❌ MoveIt не запущен. Запусти: ./scripts/start-mujoco.sh"
    exit 1
fi

trap 'echo -e "\n🛑 Прерывание"; exit 0' INT

echo "🤖 Запуск демо Pick & Place..."
PYTHONPATH="$ROOT_DIR/app/py${PYTHONPATH:+:$PYTHONPATH}" python3 app/py/demo_pick_place.py "$@"