#!/bin/bash
set -e

ROOT_DIR=$(cd "$(dirname "$0")/.." && pwd)
ROBOT_DIR="$ROOT_DIR/app/robot"
cd "$ROOT_DIR"

source /opt/ros/humble/setup.bash
[ -f install/setup.bash ] && source install/setup.bash

# Проверка, что MoveIt запущен
if ! ros2 action list 2>/dev/null | grep -q move_action; then
    echo "❌ MoveIt не запущен. Запусти: ./scripts/start-rviz.sh"
    exit 1
fi

# Режим робота (по умолчанию moveit) и порт киоска (по умолчанию 3000)
ROBOT_MODE=${ROBOT:-moveit}
PORT=${PORT:-3000}

if ss -ltn 2>/dev/null | grep -Eq "[:.]${PORT}[[:space:]]"; then
    echo "❌ Порт ${PORT} уже занят. Останови старый процесс или запусти с другим портом: PORT=3001 ./scripts/demo-kiosk.sh"
    exit 1
fi

ROBOT_PID=""
KIOSK_PID=""

cleanup() {
    echo -e "\n🛑 Остановка процессов..."
    
    if [ -n "$ROBOT_PID" ] && kill -0 "$ROBOT_PID" 2>/dev/null; then
        echo "  Остановка Python-ноды (PID $ROBOT_PID)..."
        kill "$ROBOT_PID" 2>/dev/null || true
        wait "$ROBOT_PID" 2>/dev/null || true
    fi
    
    if [ -n "$KIOSK_PID" ] && kill -0 "$KIOSK_PID" 2>/dev/null; then
        echo "  Остановка киоска (PID $KIOSK_PID)..."
        kill "$KIOSK_PID" 2>/dev/null || true
        wait "$KIOSK_PID" 2>/dev/null || true
    fi
    
    echo "✅ Готово"
}

trap cleanup INT TERM EXIT

echo "🤖 Запуск Python-ноды робота (robot_node)..."
(
    cd "$ROBOT_DIR"
    PYTHONPATH="$ROBOT_DIR${PYTHONPATH:+:$PYTHONPATH}" exec python3 -m robot.robot_node
) &
ROBOT_PID=$!

# Ждём инициализации Python-ноды
sleep 2

echo "🤖 Запуск киоска (ROBOT=$ROBOT_MODE, PORT=$PORT)..."
(
    cd "$ROOT_DIR/app/kiosk"
    ROBOT=$ROBOT_MODE PORT=$PORT exec node server.mjs
) &
KIOSK_PID=$!

echo "✅ Оба процесса запущены"
echo "  Python-нода: PID $ROBOT_PID"
echo "  Киоск: PID $KIOSK_PID"
echo "  URL: http://localhost:$PORT"
echo ""
echo "Нажми Ctrl+C для остановки"

# Ждём завершения любого из процессов
wait $ROBOT_PID $KIOSK_PID
