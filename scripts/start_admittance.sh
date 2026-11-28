#!/usr/bin/env bash
# ============================================================
# 笛卡尔空间导纳控制系统一键启动脚本
# ============================================================

set -e

SOURCE_ROS="source /opt/ros/humble/setup.bash"
SOURCE_WS="source /home/zzh/ur5e_ws/install/setup.bash"

eval $SOURCE_ROS
if [ -f /home/zzh/ur5e_ws/install/setup.bash ]; then
    eval $SOURCE_WS
fi

echo "============================================================"
echo " [Step 1/3] 检查并复位机械臂至非奇异 Home 待机姿态..."
echo "============================================================"
python3 /home/zzh/ur5e_ws/src/ur5e_scripts/reset_arm.py

echo ""
echo "============================================================"
echo " [Step 2/3] 检查力传感器重力补偿节点 (ft_gravity_compensator)..."
echo "============================================================"
if pgrep -f "ft_gravity_compensator.py" > /dev/null; then
    echo ">>> 重力补偿节点已在后台运行中。"
else
    echo ">>> 正在启动重力补偿节点..."
    nohup python3 /home/zzh/ur5e_ws/src/ur5e_scripts/ft_gravity_compensator.py > /tmp/ft_compensator.log 2>&1 &
    sleep 2
    echo ">>> 重力补偿节点已启动，输出话题: /ft_sensor/compensated_wrench"
fi

echo ""
echo "============================================================"
echo " [Step 3/3] 启动笛卡尔空间导纳控制器 (cartesian_admittance_controller)..."
echo "============================================================"
python3 /home/zzh/ur5e_ws/src/ur5e_scripts/cartesian_admittance_controller.py
