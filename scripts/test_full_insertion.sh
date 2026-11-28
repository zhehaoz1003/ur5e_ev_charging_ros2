#!/bin/bash
# ==============================================================================
# 自主充电全流程闭环测试: 眼在手视觉对准 + 导纳力控柔顺插入
# ==============================================================================

set -e

SCRIPT_DIR="/home/zzh/ur5e_ws/src/ur5e_scripts"
source /opt/ros/humble/setup.bash
if [ -f /home/zzh/ur5e_ws/install/setup.bash ]; then
    source /home/zzh/ur5e_ws/install/setup.bash
fi

cleanup() {
    kill $DETECTOR_PID $ADM_PID $FT_PID 2>/dev/null || true
}
trap cleanup EXIT

echo "=================================================================="
echo ">>> [阶段 1/4] 引导机械臂进入视觉搜寻姿态..."
echo "=================================================================="
python3 "${SCRIPT_DIR}/go_to_search_pose.py"

echo ""
echo "=================================================================="
echo ">>> [阶段 2/4] 启动眼在手视觉识别节点并执行 10cm 孔前对准..."
echo "=================================================================="
python3 "${SCRIPT_DIR}/socket_detector.py" > /tmp/socket_detector.log 2>&1 &
DETECTOR_PID=$!
sleep 2
python3 "${SCRIPT_DIR}/approach_socket.py"
kill $DETECTOR_PID 2>/dev/null || true

echo ""
echo "=================================================================="
echo ">>> [阶段 3/4] 启动六维力重力补偿与笛卡尔导纳控制器..."
echo "=================================================================="
if ! pgrep -f "ft_gravity_compensator.py" > /dev/null; then
    python3 "${SCRIPT_DIR}/ft_gravity_compensator.py" > /tmp/ft_comp.log 2>&1 &
    FT_PID=$!
    sleep 2
fi
python3 "${SCRIPT_DIR}/cartesian_admittance_controller.py" > /tmp/admittance_ctrl.log 2>&1 &
ADM_PID=$!
sleep 2

echo ""
echo "=================================================================="
echo ">>> [阶段 4/4] 执行导纳力控柔顺插接 (沿插孔轴向推进并监测触底力)..."
echo "=================================================================="
python3 "${SCRIPT_DIR}/insert_charging_plug.py" "$@"
