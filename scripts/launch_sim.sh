#!/bin/bash
pkill -9 -f gzserver || true
pkill -9 -f gzclient || true
pkill -9 -f controller_manager || true
pkill -9 -f move_group || true
sleep 1
source /opt/ros/humble/setup.bash
source /home/zzh/ur5e_ws/install/setup.bash
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH=${GAZEBO_MODEL_PATH}:/home/zzh/ur5e_ws/install/robotiq_description/share:/home/zzh/ur5e_ws/install/ur_description/share

if [ "$1" == "moveit" ]; then
  echo "=== 1. 启动带 MoveIt 规划器的 Gazebo 仿真与 RViz 界面 ==="
  ros2 launch ur_simulation_gazebo ur_sim_moveit.launch.py ur_type:=ur5e
else
  echo "=== 1. 启动无 MoveIt 规划器的 Gazebo 仿真与 RViz 界面 ==="
  ros2 launch ur_simulation_gazebo ur_sim_control.launch.py ur_type:=ur5e
fi
