#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
UR5e 精确运动学与几何雅可比矩阵模块 (UR5e Kinematics & Geometric Jacobian)
完全基于 URDF 真实连杆与关节树推导，零外部重型依赖（仅依赖 numpy）。

支持：
1. 正运动学 Forward Kinematics (FK): 输入 6 关节角 q，输出 base_link -> TCP 的 4x4 齐次变换矩阵 T
2. 几何雅可比矩阵 Geometric Jacobian: 输出 6x6 雅可比矩阵 J(q)，满足 v_base = J * q_dot
3. 阻尼最小二乘伪逆 (Damped Least Squares / Levenberg-Marquardt): 奇异点自适应抗畸变
4. 闭环逆运动学解算器 (CLIK - Closed-Loop Inverse Kinematics)
"""

import numpy as np

def rot_x(ang):
    c, s = np.cos(ang), np.sin(ang)
    return np.array([
        [1.0, 0.0, 0.0, 0.0],
        [0.0,   c,  -s, 0.0],
        [0.0,   s,   c, 0.0],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=np.float64)

def rot_y(ang):
    c, s = np.cos(ang), np.sin(ang)
    return np.array([
        [  c, 0.0,   s, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [ -s, 0.0,   c, 0.0],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=np.float64)

def rot_z(ang):
    c, s = np.cos(ang), np.sin(ang)
    return np.array([
        [  c,  -s, 0.0, 0.0],
        [  s,   c, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0]
    ], dtype=np.float64)

def trans(x, y, z):
    T = np.eye(4, dtype=np.float64)
    T[0, 3] = x
    T[1, 3] = y
    T[2, 3] = z
    return T

def rpy_to_mat(r, p, y):
    return rot_z(y) @ rot_y(p) @ rot_x(r)

def quat_to_matrix(q):
    """四元数 [x, y, z, w] -> 3x3 旋转矩阵"""
    x, y, z, w = q
    return np.array([
        [1.0 - 2.0*(y*y + z*z), 2.0*(x*y - z*w),       2.0*(x*z + y*w)],
        [2.0*(x*y + z*w),       1.0 - 2.0*(x*x + z*z), 2.0*(y*z - x*w)],
        [2.0*(x*z - y*w),       2.0*(y*z + x*w),       1.0 - 2.0*(x*x + y*y)]
    ], dtype=np.float64)

def matrix_to_quat(R):
    """3x3 旋转矩阵 -> 四元数 [x, y, z, w]"""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        S = np.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * S
        qx = (R[2, 1] - R[1, 2]) / S
        qy = (R[0, 2] - R[2, 0]) / S
        qz = (R[1, 0] - R[0, 1]) / S
    elif (R[0, 0] > R[1, 1]) and (R[0, 0] > R[2, 2]):
        S = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / S
        qx = 0.25 * S
        qy = (R[0, 1] + R[1, 0]) / S
        qz = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / S
        qx = (R[0, 1] + R[1, 0]) / S
        qy = 0.25 * S
        qz = (R[1, 2] + R[2, 1]) / S
    else:
        S = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / S
        qx = (R[0, 2] + R[2, 0]) / S
        qy = (R[1, 2] + R[2, 1]) / S
        qz = 0.25 * S
    return np.array([qx, qy, qz, qw], dtype=np.float64)

def rotation_error(R_current, R_target):
    """计算两旋转矩阵之间的姿态角误差向量 e_rot (base 坐标系表达)"""
    R_err = R_target @ R_current.T
    # 提取等效旋转轴与角度
    tr = np.clip((np.trace(R_err) - 1.0) / 2.0, -1.0, 1.0)
    theta = np.arccos(tr)
    if np.abs(theta) < 1e-6:
        return np.zeros(3, dtype=np.float64)
    axis = np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1]
    ], dtype=np.float64) / (2.0 * np.sin(theta))
    return axis * theta


class UR5eKinematics:
    """UR5e 正运动学与几何雅可比矩阵解算器"""
    def __init__(self, tcp_offset=None):
        """
        :param tcp_offset: 4x4 矩阵，从 tool0 到实际末端接触点 (TCP) 的固定安装偏移
        """
        # 1. 结构树固定几何参数 (严格对照 robot.urdf)
        self.T_base_inertia = rot_z(np.pi)  # base_link -> base_link_inertia
        
        # 6 个关节的相对原点固定变换
        self.T_joints_origin = [
            trans(0.0, 0.0, 0.1625),                                       # joint 1: shoulder_pan
            rpy_to_mat(np.pi/2, 0.0, 0.0),                                 # joint 2: shoulder_lift
            trans(-0.425, 0.0, 0.0),                                       # joint 3: elbow
            trans(-0.3922, 0.0, 0.1333),                                   # joint 4: wrist_1
            trans(0.0, -0.0997, 0.0) @ rpy_to_mat(np.pi/2, 0.0, 0.0),      # joint 5: wrist_2
            trans(0.0, 0.0996, 0.0) @ rpy_to_mat(np.pi/2, np.pi, np.pi)   # joint 6: wrist_3
        ]

        # wrist_3_link 到 tool0 变换 (为单位阵 Identity)
        self.T_w3_tool0 = np.eye(4, dtype=np.float64)

        # tool0 到 TCP 偏移 (默认包含六维力传感器 35mm + 充电插头前伸量)
        if tcp_offset is None:
            # 默认到充电枪前端受力中心: z 前伸约 150mm (0.15m)
            self.T_tool0_tcp = trans(0.0, 0.0, 0.15)
        else:
            self.T_tool0_tcp = tcp_offset

    def forward_kinematics(self, q):
        """
        计算正运动学
        :param q: 6 维关节角度数组 [rad]
        :return: T_base_tcp (4x4), joint_positions (6x3), joint_axes (6x3)
        """
        T_curr = self.T_base_inertia.copy()
        joint_positions = []
        joint_axes = []

        for i in range(6):
            # 累积到关节基座
            T_curr = T_curr @ self.T_joints_origin[i]
            # 记录第 i 个关节的原点位置及转轴方向 (在 base_link 下)
            p_joint = T_curr[:3, 3]
            z_axis = T_curr[:3, 2] # 关节绕当前 Z 轴旋转
            joint_positions.append(p_joint)
            joint_axes.append(z_axis)
            # 应用关节本身的转动 q[i]
            T_curr = T_curr @ rot_z(q[i])

        # 变换到 tool0 及 TCP
        T_tool0 = T_curr @ self.T_w3_tool0
        T_tcp = T_tool0 @ self.T_tool0_tcp

        return T_tcp, np.array(joint_positions), np.array(joint_axes)

    def geometric_jacobian(self, q):
        """
        计算几何雅可比矩阵 J(q) (在 base_link 坐标系下表达)
        v_base = J * q_dot, 其中 v_base = [v_x, v_y, v_z, omega_x, omega_y, omega_z]^T
        """
        T_tcp, joint_positions, joint_axes = self.forward_kinematics(q)
        p_tcp = T_tcp[:3, 3]

        J = np.zeros((6, 6), dtype=np.float64)
        for i in range(6):
            z_i = joint_axes[i]
            p_i = joint_positions[i]
            # 线速度部分 J_v = z_i x (p_tcp - p_i)
            J[:3, i] = np.cross(z_i, p_tcp - p_i)
            # 角速度部分 J_w = z_i
            J[3:, i] = z_i

        return J, T_tcp

    @staticmethod
    def damped_pinv(J, damping=0.02):
        """
        带阻尼的伪逆 (Damped Least Squares Pseudo-Inverse)
        J_dls = J^T * (J * J^T + lambda^2 * I)^(-1)
        自动避免奇异位置处关节角速度剧增
        """
        J_T = J.T
        reg = (damping ** 2) * np.eye(6, dtype=np.float64)
        return J_T @ np.linalg.inv(J @ J_T + reg)

    def solve_clik_step(self, q_current, p_target, R_target, v_target_cartesian, dt, Kp_pos=4.0, Kp_rot=4.0, damping=0.02, max_q_dot=1.0):
        """
        单步闭环逆运动学解算 (CLIK)
        :param q_current: 当前关节角
        :param p_target: 目标位置 (3,)
        :param R_target: 目标旋转矩阵 (3, 3)
        :param v_target_cartesian: 目标笛卡尔前馈速度 (6,) [vx, vy, vz, wx, wy, wz]
        :param dt: 控制周期
        :return: q_next (6,), q_dot_cmd (6,)
        """
        J, T_curr = self.geometric_jacobian(q_current)
        p_curr = T_curr[:3, 3]
        R_curr = T_curr[:3, :3]

        # 1. 计算位姿误差
        err_pos = p_target - p_curr
        err_rot = rotation_error(R_curr, R_target)
        err_6d = np.hstack([err_pos, err_rot])

        # 2. 闭环期望速度: 前馈速度 + 比例反馈校正
        gain_diag = np.array([Kp_pos, Kp_pos, Kp_pos, Kp_rot, Kp_rot, Kp_rot])
        v_cmd = v_target_cartesian + gain_diag * err_6d

        # 3. 雅可比阻尼伪逆解出关节角速度
        J_pinv = self.damped_pinv(J, damping=damping)
        q_dot = J_pinv @ v_cmd

        # 4. 关节角速度安全限幅
        q_dot_norm = np.max(np.abs(q_dot))
        if q_dot_norm > max_q_dot:
            q_dot = q_dot * (max_q_dot / q_dot_norm)

        # 5. 欧拉一阶积分
        q_next = q_current + q_dot * dt

        return q_next, q_dot
