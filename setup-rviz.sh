## Ubuntu 22.04 setup
# sudo apt update && sudo apt install curl -y
# export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
# curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
# sudo dpkg -i /tmp/ros2-apt-source.deb
# sudo apt update
# sudo apt upgrade
# sudo apt install ros-humble-desktop
# sudo apt install ros-humble-ros-base
# sudo apt install ros-dev-tools
# source /opt/ros/humble/setup.bash
# sudo apt install -y   ros-humble-controller-manager   ros-humble-gripper-controllers   ros-humble-hardware-interface   ros-humble-joint-state-broadcaster   ros-humble-joint-trajectory-controller   ros-humble-forward-command-controller   ros-humble-moveit   ros-humble-moveit-configs-utils   ros-humble-moveit-planners   ros-humble-moveit-ros-move-group   ros-humble-moveit-ros-visualization   ros-humble-moveit-simple-controller-manager
# echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
# source ~/.bashrc
# mkdir src 
# cd src
# git clone https://github.com/enactic/openarm_ros2 --depth=1
# git clone https://github.com/enactic/openarm_description.git --depth=1
# git clone https://github.com/enactic/openarm_mujoco.git --depth=1
# git clone https://github.com/ros-controls/mujoco_ros2_control.git --depth=1
# cd ..
# sudo apt update
# sudo add-apt-repository -y ppa:openarm/main
# sudo apt install -y software-properties-common
# sudo apt install -y libopenarm-can-dev openarm-can-utils
# sudo apt install ros-humble-zed-description
# sudo apt install ros-humble-pymoveit2
# sudo apt install ros-humble-mujoco-ros2-control
# source /opt/ros/humble/setup.bash
# source install/setup.bash 
# colcon build 
# export PYTHONPATH=$PWD/src:$PYTHONPATH
# pip install --user mujoco numpy
# sudo apt install ros-humble-ros2-control ros-humble-ros2-controllers
# rosdep install --from-paths src --ignore-src -r -y
# colcon build --packages-up-to mujoco_ros2_control_demos
# source install/setup.bash

source /opt/ros/humble/setup.bash
source install/setup.bash

cleanup() {
    pkill -f "demo.launch.py" 2>/dev/null
    pkill -f "rviz2" 2>/dev/null
}

trap cleanup EXIT

ros2 launch openarm_bimanual_moveit_config demo.launch.py use_rviz:=false &
sleep 3
rviz2 -d config/minimal.rviz
