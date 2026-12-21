#!/bin/bash
set -e

# Источники ROS
source /opt/ros/humble/setup.bash
source install/setup.bash

# Проверка, что MoveIt не запущен
if pgrep -f "demo.launch.py" > /dev/null; then
    echo "⚠️  MoveIt уже запущен"
else
    echo "🚀 Запуск MoveIt..."
    ros2 launch openarm_bimanual_moveit_config demo.launch.py use_rviz:=false &
    MOVEIT_PID=$!
    
    # Ждём появления /move_action
    echo "⏳ Ожидание MoveIt..."
    for i in {1..10}; do
        if ros2 action list 2>/dev/null | grep -q move_action; then
            echo "✅ MoveIt готов"
            break
        fi
        sleep 1
    done
    
    if ! ros2 action list 2>/dev/null | grep -q move_action; then
        echo "❌ MoveIt не запустился"
        kill $MOVEIT_PID 2>/dev/null
        exit 1
    fi
fi

# Запуск RViz
echo "🎨 Запуск RViz..."
rviz2 -d config/minimal.rviz

# При выходе из RViz — убиваем MoveIt
if [ ! -z "$MOVEIT_PID" ]; then
    echo "🛑 Остановка MoveIt..."
    kill $MOVEIT_PID 2>/dev/null
fi
