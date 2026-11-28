# UR5e 自主电动汽车充电机械臂仿真系统 (ROS 2 Humble + Gazebo)

基于 **UR5e 六轴机械臂 + 末端六维力传感器 (FT Sensor) + 眼在手 RGB-D 相机 (Eye-in-Hand)** 构建的自主充电插拔仿真系统，完整实现从 **6-DoF 视觉引导对准** 到 **笛卡尔导纳柔顺插接** 的全流程闭环控制。

![Gazebo 柔顺插接完成效果](media/gazebo_insertion_seated.jpg)

---

## 核心特性

1. **自研轻量化运动学与逆解库 (`ur5e_kinematics.py`)**
   - 严格对照 URDF 连杆树推导正运动学（FK）与几何雅可比矩阵 $J(q)$，零重型外部依赖。
   - 阻尼最小二乘闭环逆运动学（DLS-CLIK），在奇异点附近自动抑制关节角速度发散。
2. **末端六维力重力补偿与笛卡尔导纳控制**
   - `ft_gravity_compensator.py` 实时剥离充电枪末端负载（$0.45\,\text{kg}$）随腕部姿态变化的重力分量与零偏。
   - `cartesian_admittance_controller.py` 在 `50 Hz` 下离散积分二阶虚拟质量-阻尼-刚度系统（$M_d = 6.0\,\text{kg}, D_d = 180.0\,\text{N}\cdot\text{s/m}, K_d = 50.0\,\text{N/m}$），结合一阶低通滤波与 Colgate 接触稳定性参数，支持弹性顺应与零力拖动模式切换。
3. **Eye-in-Hand 6-DoF 视觉识别与 5 阶多项式平滑对准**
   - `socket_detector.py` 检测插座上方 ArUco 标靶（`DICT_4X4_50`, `ID=0`），通过 TF2 转换至 `base_link` 并广播孔心 `charging_socket_hole` 与孔前 `10 cm` 待命位姿 `pre_insertion_pose`。
   - `approach_socket.py` 采用 **5 阶多项式极小加加速度（Minimum Jerk）** 规划算法，实现位置、速度、加速度全程连续的无冲击同轴对准。
4. **高保真物理倒角插接与偏置自纠偏**
   - 充电母座建模为带 $45^\circ$ 内凹导向斜坡的 `28 mm × 28 mm` 腔体（适配 $\Phi 24\,\text{mm}$ 导向芯轴），并配置贴近橡胶护套特性的柔顺接触刚度（`kp = 20000.0, kd = 200.0, mu = 0.15`）。
   - `insert_charging_plug.py` 支持侧向“顺坡下驴”自适应跟随、遇阻自动降速与**“绝对坐标 + 轴向触底力 + 位移停滞”三重互锁判据**，可在 `6 mm` 人为对准偏差下自主滑入并稳态保压。

---

## 系统架构

```mermaid
flowchart TD
    G["Gazebo 11 仿真环境<br/>(UR5e + RGB-D相机 + 六维力传感器 + 45°倒角充电插座)"]
    G -->|/ft_sensor/wrench| FT["ft_gravity_compensator.py<br/>末端负载重力与零偏补偿"]
    G -->|/camera/color/image_raw & camera_info| VIS["socket_detector.py<br/>ArUco PnP + TF2 6-DoF 位姿解算"]
    G -->|/joint_states| KIN["ur5e_kinematics.py<br/>FK / 几何雅可比 / DLS-CLIK"]

    FT -->|/ft_sensor/compensated_wrench| ADM["cartesian_admittance_controller.py<br/>50Hz 笛卡尔空间导纳控制器"]
    VIS -->|/charging_socket/pre_insertion_pose| APP["approach_socket.py<br/>5 阶极小加加速度平滑对准"]
    KIN --> ADM
    KIN --> APP

    APP -->|/joint_trajectory_controller/joint_trajectory| G
    INS["insert_charging_plug.py<br/>侧向自适应跟随 + 三重互锁插接"] -->|/admittance_controller/target_pose| ADM
    ADM -->|/joint_trajectory_controller/joint_trajectory| G
```

---

## 目录结构

```text
ur5e_ev_charging_ros2/
├── README.md                          # 项目说明文档
├── .gitignore
├── docs/
│   └── troubleshooting_lessons.md     # 工程踩坑与调优全记录 (含仿真/控制核心经验)
├── ur5e_scripts/
│   ├── ur5e_kinematics.py             # UR5e 正运动学、几何雅可比与 DLS-CLIK
│   ├── ft_gravity_compensator.py      # 六维力传感器重力与零偏补偿节点
│   ├── cartesian_admittance_controller.py  # 笛卡尔空间导纳控制器
│   ├── go_to_search_pose.py           # 无奇异点视觉搜寻姿态引导
│   ├── socket_detector.py             # 眼在手 ArUco 视觉识别与 TF 广播节点
│   ├── approach_socket.py             # 5 阶多项式平滑对准进近节点
│   ├── insert_charging_plug.py        # 导纳柔顺插接控制节点 (支持 --offset-y/z 偏置测试)
│   ├── push_arm.py                    # Gazebo 仿真时钟同步外力测试工具
│   └── reset_arm.py                   # 机械臂安全复位脚本
├── models/
│   ├── charging_plug/charging_plug.xacro   # 充电枪公头工装 Xacro 模型
│   ├── charging_socket/                    # 带 45° 内凹导向槽与 ArUco 标靶的充电母座模型
│   └── urdf/ur.urdf.xacro                  # 集成传感器与充电枪的 UR5e URDF 主文件
├── scripts/
│   ├── launch_sim.sh                  # Gazebo + RViz 一键启动脚本 (自动 source 工作区与模型路径)
│   ├── start_admittance.sh            # 导纳控制单独测试一键启动脚本
│   ├── test_vision_alignment.sh       # 视觉识别与孔前对准测试脚本
│   ├── test_full_insertion.sh         # 全流程闭环测试脚本 (视觉对准 + 导纳柔顺插入)
│   └── upgrade_socket_funnel.py       # World 文件插座模型升级脚本
└── media/
    ├── camera_aruco_view.png          # 眼在手相机搜寻视角实拍
    └── gazebo_insertion_seated.jpg    # Gazebo 插接完成贴合视角
```

---

## 快速运行 (Ubuntu 22.04 + ROS 2 Humble)

### 1. 环境依赖
* Ubuntu 22.04 + ROS 2 Humble
* `ur_simulation_gazebo` / `ur_description`
* Python 3 依赖：`numpy`, `opencv-python` / `opencv-contrib-python` (`cv2.aruco`), `cv_bridge`, `tf2_ros`

### 2. 启动 Gazebo 与 RViz 仿真环境（终端 1）
> 注：`ur_simulation_gazebo` 编译在本地工作区 `~/ur5e_ws` 中，需先加载工作区环境变量并配置 `GAZEBO_MODEL_PATH`，直接通过启动脚本一键拉起：
```bash
cd ~/ur5e_ws && ./launch_sim.sh
```
*(对应本仓库 `scripts/launch_sim.sh`)*

### 3. 运行全流程自主视觉对准 + 导纳柔顺插接（终端 2）
* **标准对准插接**：
  ```bash
  ./scripts/test_full_insertion.sh
  ```
* **故意注入 `6 mm` 横向偏差测试（验证 $45^\circ$ 倒角 + 导纳自适应纠偏）**：
  ```bash
  ./scripts/test_full_insertion.sh --offset-y 0.006
  ```

### 4. 单独测试笛卡尔导纳柔顺响应
```bash
./scripts/start_admittance.sh
# 另开终端向末端施加世界坐标系 25N 推力测试退让与回弹：
python3 ur5e_scripts/push_arm.py --fx -25.0 --duration 5.0
```

---

## 踩坑与调试笔记

项目开发过程中完整记录了从时钟同步、OpenCV 版本差异、奇异点自碰撞到刚体接触稳定性的排查过程，详见：
* [工程踩坑与调优全记录 (docs/troubleshooting_lessons.md)](docs/troubleshooting_lessons.md)
