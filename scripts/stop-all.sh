#!/bin/bash

echo "🛑 Остановка всех процессов..."

# ROS процессы
pkill -f "demo.launch.py" 2>/dev/null && echo "  ✅ MoveIt остановлен"
pkill -f "openarm_mujoco.launch.py" 2>/dev/null && echo "  ✅ MuJoCo остановлен"
pkill -f "rviz2" 2>/dev/null && echo "  ✅ RViz остановлен"

# Node.js процессы
pkill -f "node app/js/demo-move.mjs" 2>/dev/null && echo "  ✅ JS демо остановлен"
pkill -f "node server.mjs" 2>/dev/null && echo "  ✅ Киоск остановлен"

# Python процессы
pkill -f "demo-move.py" 2>/dev/null && echo "  ✅ Python демо остановлен"

echo "✅ Готово"
