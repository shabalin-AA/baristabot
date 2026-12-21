#!/bin/bash

echo "🔍 Проверка ROS 2..."

# Источники
source /opt/ros/humble/setup.bash
source install/setup.bash 2>/dev/null || true

# Действия
echo -n "  /move_action: "
if ros2 action list 2>/dev/null | grep -q move_action; then
    echo "✅ доступен"
else
    echo "❌ недоступен"
fi

# Топики
echo -n "  /joint_states: "
if ros2 topic list 2>/dev/null | grep -q joint_states; then
    echo "✅ публикуется"
else
    echo "❌ не публикуется"
fi

# Ноды
echo -n "  MoveIt ноды: "
NODE_COUNT=$(ros2 node list 2>/dev/null | wc -l)
echo "$NODE_COUNT нод"

# TF
echo -n "  TF frames: "
if command -v ros2 run &> /dev/null; then
    FRAME_COUNT=$(ros2 run tf2_tools view_frames 2>/dev/null | grep -c "frame" || echo "0")
    echo "$FRAME_COUNT фреймов"
else
    echo "⚠️  tf2_tools не установлен"
fi
