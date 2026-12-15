source /opt/ros/humble/setup.bash
source install/setup.bash

python3 ./config/cleanup_ros.py
ros2 launch ./config/openarm_mujoco.launch.py "$@"

# python3 app/py/demo-move.py
