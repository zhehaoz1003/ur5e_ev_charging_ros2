#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
笛卡尔空间导纳控制器 (Cartesian Space Admittance Controller)
适用于：UR5e 机械臂 + 末端六维力传感器 (FT Sensor) + 充电枪工装

核心原理：
1. 订阅去重力与零偏后的纯净外力话题 /ft_sensor/compensated_wrench；
2. 订阅机械臂当前关节状态 /joint_states 并结合 UR5eKinematics 解算当前 TCP 位姿；
3. 建立笛卡尔空间二阶虚拟物理系统：
      M_d * e_ddot + D_d * e_dot + K_d * e = F_ext
   其中 e = x_c - x_d (顺应位姿与名义期望位姿之差)；
4. 通过半隐式欧拉法高频离散积分，求解顺应位移偏量 e 与速度 e_dot；
5. 采用阻尼最小二乘闭环逆运动学 (DLS-CLIK)，将顺应位姿映射为平滑关节位置指令；
6. 向 /joint_trajectory_controller/joint_trajectory 实时下发单点轨迹；
7. 具备多重工业安全防护：
   - 力死区过滤 (Deadband) & 接触冲击力饱和限幅 (Saturation)
   - 笛卡尔空间位移限幅 (Displacement Clamping) & 顺应速度限幅 (Velocity Clamping)
   - 奇异点自动阻尼规避与关节角速度限幅
8. 提供服务支持：
   - /admittance_controller/set_equilibrium: 重置当前点为名义平衡位姿
   - /admittance_controller/toggle_free_float: 一键切换刚度弹性模式 (K>0) 与零力拖动示教模式 (K=0)
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.parameter import Parameter
from builtin_interfaces.msg import Duration, Time

import numpy as np

from geometry_msgs.msg import WrenchStamped, PoseStamped
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger, SetBool

from ur5e_kinematics import UR5eKinematics, matrix_to_quat, quat_to_matrix, rot_x, rot_y, rot_z

class CartesianAdmittanceController(Node):
    def __init__(self):
        super().__init__(
            'cartesian_admittance_controller',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )

        # ---------------- 1. 参数声明与配置 ----------------
        try:
            self.declare_parameter('use_sim_time', True)        # 默认与仿真时钟保持同步
        except Exception:
            pass
        self.declare_parameter('mass_trans', 6.0)
        self.declare_parameter('mass_rot', 0.5)
        self.declare_parameter('damping_trans', 180.0)
        self.declare_parameter('damping_rot', 20.0)
        self.declare_parameter('stiffness_trans', 50.0)
        self.declare_parameter('stiffness_rot', 10.0)

        # 控制周期与安全边界
        self.declare_parameter('control_rate_hz', 50.0)      # 50 Hz (20ms)
        self.declare_parameter('force_deadband', 2.5)        # 提高力死区至 2.5N，彻底阻断初始微小残余重力漂移
        self.declare_parameter('torque_deadband', 0.2)       # 提高扭矩死区至 0.2 Nm
        self.declare_parameter('max_force_sat', 60.0)        # 最大受力饱和限幅 60N
        self.declare_parameter('max_torque_sat', 6.0)        # 最大扭矩饱和限幅 6Nm
        self.declare_parameter('max_disp_trans', 0.08)       # 最大顺应平移 80mm
        self.declare_parameter('max_disp_rot', 0.25)         # 最大顺应旋转 ~14 deg
        self.declare_parameter('max_cart_vel_trans', 0.15)   # 最大顺应线速度 0.15 m/s
        self.declare_parameter('max_cart_vel_rot', 0.5)      # 最大顺应角速度 0.5 rad/s
        self.declare_parameter('max_joint_vel', 0.8)         # 关节最大角速度 0.8 rad/s
        self.declare_parameter('max_singularity_cond', 35.0) # 奇异度条件数警戒线，超过则安全挂起防塌陷

        # 读取参数
        m_t = float(self.get_parameter('mass_trans').value)
        m_r = float(self.get_parameter('mass_rot').value)
        d_t = float(self.get_parameter('damping_trans').value)
        d_r = float(self.get_parameter('damping_rot').value)
        k_t = float(self.get_parameter('stiffness_trans').value)
        k_r = float(self.get_parameter('stiffness_rot').value)

        self.M_d = np.array([m_t, m_t, m_t, m_r, m_r, m_r], dtype=np.float64)
        self.D_d = np.array([d_t, d_t, d_t, d_r, d_r, d_r], dtype=np.float64)
        self.K_d = np.array([k_t, k_t, k_t, k_r, k_r, k_r], dtype=np.float64)
        self.K_d_nominal = self.K_d.copy()  # 保存非零刚度供切换恢复

        self.rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.dt = 1.0 / self.rate_hz
        self.f_deadband = float(self.get_parameter('force_deadband').value)
        self.t_deadband = float(self.get_parameter('torque_deadband').value)
        self.f_max = float(self.get_parameter('max_force_sat').value)
        self.t_max = float(self.get_parameter('max_torque_sat').value)
        self.max_disp_trans = float(self.get_parameter('max_disp_trans').value)
        self.max_disp_rot = float(self.get_parameter('max_disp_rot').value)
        self.max_v_trans = float(self.get_parameter('max_cart_vel_trans').value)
        self.max_v_rot = float(self.get_parameter('max_cart_vel_rot').value)
        self.max_joint_vel = float(self.get_parameter('max_joint_vel').value)
        self.max_singularity_cond = float(self.get_parameter('max_singularity_cond').value)

        # ---------------- 2. 运动学解算器初始化 ----------------
        self.kin = UR5eKinematics()

        self.joint_names = [
            'shoulder_pan_joint',
            'shoulder_lift_joint',
            'elbow_joint',
            'wrist_1_joint',
            'wrist_2_joint',
            'wrist_3_joint'
        ]

        # ---------------- 3. 控制器内部状态变量 ----------------
        self.current_q = None
        self.current_q_dot = None
        self.cmd_q = None           # 内部指令参考状态 (解决物理滞后下坠漂移的关键)
        self.has_received_joints = False

        # 传感器外力缓存 (在 base_link 坐标系下表达)
        self.f_ext_base = np.zeros(6, dtype=np.float64)
        self.f_equilibrium_bias = np.zeros(6, dtype=np.float64)  # 平衡态力零偏自动补偿
        self.bias_samples = []
        self.has_received_wrench = False

        # 导纳状态：位移偏量 e=[dx, dy, dz, drx, dry, drz], 顺应速度 v_c, 顺应加速度 a_c
        self.e = np.zeros(6, dtype=np.float64)
        self.v_c = np.zeros(6, dtype=np.float64)
        self.a_c = np.zeros(6, dtype=np.float64)

        # 平衡期望位姿 x_d
        self.p_desired = None
        self.R_desired = None
        self.is_equilibrium_set = False

        # 控制器使能开关
        self.is_active = False
        self.free_float_mode = False

        # ---------------- 4. 订阅与发布 ----------------
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 订阅去重力后的外力
        self.sub_wrench = self.create_subscription(
            WrenchStamped,
            '/ft_sensor/compensated_wrench',
            self.wrench_callback,
            qos_sensor
        )

        # 订阅关节状态
        self.sub_joint_states = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_states_callback,
            10
        )

        # 订阅外部指定的目标名义位姿 (可选)
        self.sub_target_pose = self.create_subscription(
            PoseStamped,
            '/admittance_controller/target_pose',
            self.target_pose_callback,
            10
        )

        # 发布给底层关节轨迹控制器
        self.pub_traj = self.create_publisher(
            JointTrajectory,
            '/joint_trajectory_controller/joint_trajectory',
            10
        )

        # 发布顺应后的实际末端笛卡尔位姿 (供 RViz 观测)
        self.pub_compliant_pose = self.create_publisher(
            PoseStamped,
            '/admittance_controller/compliant_pose',
            10
        )

        # 发布控制器状态遥测数据 [F_ext(6), e(6), v_c(6)]
        self.pub_telemetry = self.create_publisher(
            Float64MultiArray,
            '/admittance_controller/telemetry',
            10
        )

        # ---------------- 5. 交互服务 ----------------
        self.srv_set_equilibrium = self.create_service(
            Trigger,
            '/admittance_controller/set_equilibrium',
            self.handle_set_equilibrium
        )

        self.srv_toggle_float = self.create_service(
            SetBool,
            '/admittance_controller/toggle_free_float',
            self.handle_toggle_free_float
        )

        self.srv_enable = self.create_service(
            SetBool,
            '/admittance_controller/enable',
            self.handle_enable
        )

        # ---------------- 6. 高频定时器主控制循环 ----------------
        self.timer = self.create_timer(self.dt, self.control_cycle)

        self.get_logger().info('====================================================')
        self.get_logger().info('笛卡尔空间导纳控制器 [CartesianAdmittanceController] 初始化完成')
        self.get_logger().info(f'控制循环频率: {self.rate_hz} Hz (周期 dt={self.dt*1000:.1f} ms)')
        self.get_logger().info(f'虚拟质量 M_d: {self.M_d.tolist()}')
        self.get_logger().info(f'虚拟阻尼 D_d: {self.D_d.tolist()}')
        self.get_logger().info(f'虚拟刚度 K_d: {self.K_d.tolist()}')
        self.get_logger().info('等待接收 /joint_states 与 /ft_sensor/compensated_wrench 数据...')
        self.get_logger().info('====================================================')

    def joint_states_callback(self, msg: JointState):
        """解析关节状态，严格按照 joint_names 顺序排列"""
        try:
            name_idx = {name: i for i, name in enumerate(msg.name)}
            q = np.zeros(6, dtype=np.float64)
            q_dot = np.zeros(6, dtype=np.float64)
            for j, name in enumerate(self.joint_names):
                idx = name_idx[name]
                q[j] = msg.position[idx]
                if len(msg.velocity) > idx:
                    q_dot[j] = msg.velocity[idx]

            self.current_q = q
            self.current_q_dot = q_dot
            self.has_received_joints = True

            # 初次接收到关节数据且未设置平衡位姿时，自动设定初始平衡位姿
            if not self.is_equilibrium_set:
                T_tcp, _, _ = self.kin.forward_kinematics(self.current_q)
                self.p_desired = T_tcp[:3, 3].copy()
                self.R_desired = T_tcp[:3, :3].copy()
                self.cmd_q = self.current_q.copy()
                self.is_equilibrium_set = True
                self.is_active = True
                self.get_logger().info(f'>>> 已自动锁定初始末端平衡位姿: p_d={np.round(self.p_desired, 4).tolist()}')
                self.get_logger().info('>>> 导纳控制器已自动使能 (is_active=True)')
        except Exception as e:
            self.get_logger().warn(f'解析 /joint_states 异常: {str(e)}')

    def wrench_callback(self, msg: WrenchStamped):
        """
        接收传感器外力并转换到 base_link 坐标系
        力传感器 link: ft_sensor_link / tool0
        根据当前正运动学姿态 R_base_tool 将传感器测得的力与力矩旋转到 base_link
        """
        if self.current_q is None:
            return

        f_raw = np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z], dtype=np.float64)
        t_raw = np.array([msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z], dtype=np.float64)

        # 0. 平衡初始态自动去皮校准 (Tare / Zeroing)
        w_in = np.hstack([f_raw, t_raw])
        if len(self.bias_samples) < 20:
            self.bias_samples.append(w_in)
            if len(self.bias_samples) == 20:
                self.f_equilibrium_bias = np.mean(self.bias_samples, axis=0)
                self.get_logger().info(f'>>> [Auto Tare] 初始平衡态外力零偏已自动校准清零: {np.round(self.f_equilibrium_bias[:3], 3).tolist()} N')
            return

        f_raw = f_raw - self.f_equilibrium_bias[:3]
        t_raw = t_raw - self.f_equilibrium_bias[3:]

        # 1. 死区滤波 (Deadband)
        f_norm = np.linalg.norm(f_raw)
        if f_norm < self.f_deadband:
            f_clean = np.zeros(3)
        else:
            f_clean = f_raw * ((f_norm - self.f_deadband) / f_norm)

        t_norm = np.linalg.norm(t_raw)
        if t_norm < self.t_deadband:
            t_clean = np.zeros(3)
        else:
            t_clean = t_raw * ((t_norm - self.t_deadband) / t_norm)

        # 2. 幅值安全饱和截断 (Saturation)
        f_clean = np.clip(f_clean, -self.f_max, self.f_max)
        t_clean = np.clip(t_clean, -self.t_max, self.t_max)

        # 3. 坐标系旋转：sensor frame -> base_link
        # 根据当前关节角计算传感器姿态旋转矩阵 R_base_tool
        T_tcp, _, _ = self.kin.forward_kinematics(self.current_q)
        R_base_tool = T_tcp[:3, :3]

        f_base = R_base_tool @ f_clean
        t_base = R_base_tool @ t_clean

        # 一阶低通滤波 (LPF)，消除 Gazebo 硬刚体碰撞 1ms 离散尖峰脉冲
        f_new = np.hstack([f_base, t_base])
        self.f_ext_base = 0.25 * f_new + 0.75 * self.f_ext_base
        self.has_received_wrench = True

    def target_pose_callback(self, msg: PoseStamped):
        """外部输入动态目标名义平衡位姿"""
        p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z], dtype=np.float64)
        q = np.array([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w], dtype=np.float64)
        R = quat_to_matrix(q)
        self.p_desired = p
        self.R_desired = R
        self.is_equilibrium_set = True

    def control_cycle(self):
        """核心导纳动力学积分与运动学控制主循环"""
        if not self.is_active or not self.has_received_joints or not self.is_equilibrium_set:
            return

        dt = self.dt
        F_ext = self.f_ext_base if self.has_received_wrench else np.zeros(6)

        # ---------------- 1. 求解二阶导纳动力学方程 ----------------
        # M_d * a_c = F_ext - D_d * v_c - K_d * e
        force_net = F_ext - (self.D_d * self.v_c) - (self.K_d * self.e)
        self.a_c = force_net / self.M_d

        # ---------------- 2. 半隐式欧拉积分 (Semi-Implicit Euler) ----------------
        self.v_c = self.v_c + self.a_c * dt

        # 顺应速度安全截断
        self.v_c[:3] = np.clip(self.v_c[:3], -self.max_v_trans, self.max_v_trans)
        self.v_c[3:] = np.clip(self.v_c[3:], -self.max_v_rot, self.max_v_rot)

        # 积分得到顺应位移偏量 e
        self.e = self.e + self.v_c * dt

        # 顺应位移安全截断 (防飞车/防越界)
        self.e[:3] = np.clip(self.e[:3], -self.max_disp_trans, self.max_disp_trans)
        self.e[3:] = np.clip(self.e[3:], -self.max_disp_rot, self.max_disp_rot)

        # ---------------- 3. 计算期望顺应位姿 x_c ----------------
        # 平移部分: p_compliant = p_desired + e[:3]
        p_c = self.p_desired + self.e[:3]

        # 旋转部分: R_compliant = Delta_R * R_desired
        delta_rot = self.e[3:]
        # 利用小角近似或罗德里格斯公式构造增量旋转矩阵
        R_delta = rot_z(delta_rot[2])[:3, :3] @ rot_y(delta_rot[1])[:3, :3] @ rot_x(delta_rot[0])[:3, :3]
        R_c = R_delta @ self.R_desired

        # ---------------- 3.5 奇异点检测与安全悬挂保护 ----------------
        q_eval = self.cmd_q if self.cmd_q is not None else self.current_q
        J, T_curr = self.kin.geometric_jacobian(q_eval)
        cond_num = np.linalg.cond(J)
        if cond_num > self.max_singularity_cond:
            self.get_logger().warn(
                f'>>> [Safety Alert] 机械臂处于严重奇异点 (条件数 {cond_num:.1f} > {self.max_singularity_cond})！\n'
                f'>>> 为防止逆运动学发散导致塌陷，导纳控制器已安全挂起。\n'
                f'>>> 请在终端运行 python3 ~/ur5e_ws/src/ur5e_scripts/reset_arm.py 将机械臂移至正常悬空待机姿态。',
                throttle_duration_sec=2.0
            )
            return

        # ---------------- 3.6 外力传感器数据就绪检查 ----------------
        if not self.has_received_wrench:
            self.get_logger().warn(
                '>>> [Wait Warning] 尚未收到 /ft_sensor/compensated_wrench 外力数据。\n'
                '>>> 请确认重力补偿节点已启动: python3 ~/ur5e_ws/src/ur5e_scripts/ft_gravity_compensator.py',
                throttle_duration_sec=3.0
            )

        # ---------------- 4. 闭环逆运动学解算 (CLIK) ----------------
        # 核心：必须基于内部指令状态 self.cmd_q 进行积分，严禁直接对含有重力形变滞后的 self.current_q 积分
        q_base_integ = self.cmd_q if self.cmd_q is not None else self.current_q
        q_next, q_dot_cmd = self.kin.solve_clik_step(
            q_current=q_base_integ,
            p_target=p_c,
            R_target=R_c,
            v_target_cartesian=self.v_c,
            dt=dt,
            Kp_pos=5.0,
            Kp_rot=5.0,
            damping=0.02,
            max_q_dot=self.max_joint_vel
        )
        self.cmd_q = q_next.copy()

        # ---------------- 5. 发布关节轨迹控制指令 ----------------
        traj_msg = JointTrajectory()
        # 设为 0 (Time(sec=0, nanosec=0)) 表示由 JointTrajectoryController 立即执行，规避时钟不同步
        traj_msg.header.stamp = Time(sec=0, nanosec=0)
        traj_msg.header.frame_id = 'base_link'
        traj_msg.joint_names = self.joint_names

        pt = JointTrajectoryPoint()
        pt.positions = [float(val) for val in q_next]
        pt.velocities = [float(val) for val in q_dot_cmd]
        # 设定控制周期的超前执行时间 (dt)
        pt.time_from_start = Duration(sec=0, nanosec=int(dt * 1e9))
        traj_msg.points.append(pt)

        self.pub_traj.publish(traj_msg)

        # ---------------- 6. 发布状态与诊断数据 ----------------
        # 顺应末端位姿 PoseStamped
        pose_msg = PoseStamped()
        pose_msg.header.stamp = traj_msg.header.stamp
        pose_msg.header.frame_id = 'base_link'
        pose_msg.pose.position.x = float(p_c[0])
        pose_msg.pose.position.y = float(p_c[1])
        pose_msg.pose.position.z = float(p_c[2])
        q_quat = matrix_to_quat(R_c)
        pose_msg.pose.orientation.x = float(q_quat[0])
        pose_msg.pose.orientation.y = float(q_quat[1])
        pose_msg.pose.orientation.z = float(q_quat[2])
        pose_msg.pose.orientation.w = float(q_quat[3])
        self.pub_compliant_pose.publish(pose_msg)

        # 遥测数据: [F_ext(6), e(6), v_c(6)]
        telem_msg = Float64MultiArray()
        telem_msg.data = np.hstack([F_ext, self.e, self.v_c]).tolist()
        self.pub_telemetry.publish(telem_msg)

    # ---------------- 7. 服务回调函数 ----------------
    def handle_set_equilibrium(self, request, response):
        """将当前末端位姿重置为名义平衡位姿，并清零顺应偏移"""
        if self.current_q is None:
            response.success = False
            response.message = '未获取到关节状态，重置失败'
            return response

        T_tcp, _, _ = self.kin.forward_kinematics(self.current_q)
        self.p_desired = T_tcp[:3, 3].copy()
        self.R_desired = T_tcp[:3, :3].copy()
        self.cmd_q = self.current_q.copy()
        self.e = np.zeros(6, dtype=np.float64)
        self.v_c = np.zeros(6, dtype=np.float64)
        self.a_c = np.zeros(6, dtype=np.float64)
        self.bias_samples = []
        self.is_equilibrium_set = True

        response.success = True
        response.message = f'已重置平衡位姿: p={np.round(self.p_desired, 4).tolist()}'
        self.get_logger().info(f'>>> [Service] {response.message}')
        return response

    def handle_toggle_free_float(self, request: SetBool.Request, response: SetBool.Response):
        """切换刚度弹性模式 (K>0) 与零力拖动浮动模式 (K=0)"""
        enable_float = request.data
        if enable_float:
            self.K_d = np.zeros(6, dtype=np.float64)
            # 浮动模式下略微提高虚拟阻尼，保证手推手感平顺不发散
            self.D_d = self.D_d * 1.5
            self.free_float_mode = True
            response.success = True
            response.message = '已切换至【零力拖动示教模式】(刚度 K_d=0)'
        else:
            self.K_d = self.K_d_nominal.copy()
            self.D_d = self.D_d / 1.5
            self.free_float_mode = False
            # 恢复刚度时，将当前位置设为新平衡点，防止突然猛跳回原点
            self.handle_set_equilibrium(None, Trigger.Response())
            response.success = True
            response.message = '已恢复至【刚度顺应模式】(K_d>0)'

        self.get_logger().info(f'>>> [Service] {response.message}')
        return response

    def handle_enable(self, request: SetBool.Request, response: SetBool.Response):
        """启停控制器"""
        self.is_active = request.data
        status_str = "使能启用" if self.is_active else "暂停停止"
        response.success = True
        response.message = f'导纳控制器已{status_str}'
        self.get_logger().info(f'>>> [Service] {response.message}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CartesianAdmittanceController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
