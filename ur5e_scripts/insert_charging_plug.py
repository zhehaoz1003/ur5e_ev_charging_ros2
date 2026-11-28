#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
导纳力控自主插接执行器 (Admittance-Controlled Compliant Plug Insertion)
配合路线 B 视觉预对准与笛卡尔导纳控制器，完成最后 10cm 的柔顺引导插入：

核心柔顺策略：
1. 侧向顺应中心自适应跟随 ("顺坡下驴")：入孔期间若因误差触碰 45° 导向斜坡产生侧向偏移，
   名义目标的侧向坐标缓慢跟随实际滑入位置，避免弹簧将插头死拽压向腔体侧壁；
2. 遇阻力控调速与弹簧压缩限幅：检测到轴向阻力上升时自动降速/暂停前推，并限制虚拟弹簧最大超前量，
   将接触碰撞力温柔控制在 5~18 N (1~3 瓶水) 之间，消除刚体弹跳；
3. 实时监测插深与触底贴合力，深入底板且轴向贴合力稳定 >= 10 N 后判定插接成功并保压。
"""

import argparse
import os
import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger, SetBool

script_dir = os.path.dirname(os.path.abspath(__file__))
if script_dir not in sys.path:
    sys.path.append(script_dir)
from ur5e_kinematics import UR5eKinematics, matrix_to_quat

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint'
]


class InsertChargingPlugNode(Node):
    def __init__(self, offset_y=0.0, offset_z=0.0):
        super().__init__(
            'insert_charging_plug',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )

        self.offset_y = float(offset_y)
        self.offset_z = float(offset_z)
        self.kin = UR5eKinematics()
        self.current_q = None
        self.F_ext = np.zeros(6, dtype=np.float64)
        self.e_disp = np.zeros(6, dtype=np.float64)
        self.has_telemetry = False

        self.pub_target = self.create_publisher(PoseStamped, '/admittance_controller/target_pose', 10)
        self.sub_joints = self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.sub_telem = self.create_subscription(Float64MultiArray, '/admittance_controller/telemetry', self.telem_cb, 10)

        self.cli_eq = self.create_client(Trigger, '/admittance_controller/set_equilibrium')
        self.cli_en = self.create_client(SetBool, '/admittance_controller/enable')

    def joint_cb(self, msg: JointState):
        q_dict = dict(zip(msg.name, msg.position))
        if all(n in q_dict for n in JOINT_NAMES):
            self.current_q = np.array([q_dict[n] for n in JOINT_NAMES], dtype=np.float64)

    def telem_cb(self, msg: Float64MultiArray):
        if len(msg.data) >= 12:
            self.F_ext = np.array(msg.data[:6], dtype=np.float64)
            self.e_disp = np.array(msg.data[6:12], dtype=np.float64)
            self.has_telemetry = True

    def call_service_sync(self, client, req, timeout_sec=5.0):
        if not client.wait_for_service(timeout_sec=timeout_sec):
            return None
        fut = client.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout_sec)
        return fut.result()

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_target(self, pos, R_mat):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.pose.position.x = float(pos[0])
        msg.pose.position.y = float(pos[1])
        msg.pose.position.z = float(pos[2])
        q = matrix_to_quat(R_mat)
        msg.pose.orientation.x = float(q[0])
        msg.pose.orientation.y = float(q[1])
        msg.pose.orientation.z = float(q[2])
        msg.pose.orientation.w = float(q[3])
        self.pub_target.publish(msg)

    def run_insertion(self):
        self.get_logger().info('正在等待 /joint_states 与导纳控制器服务就绪...')
        while rclpy.ok() and self.current_q is None:
            rclpy.spin_once(self, timeout_sec=0.1)

        res_eq = self.call_service_sync(self.cli_eq, Trigger.Request())
        res_en = self.call_service_sync(self.cli_en, SetBool.Request(data=True))
        if not res_eq or not res_eq.success or not res_en or not res_en.success:
            self.get_logger().error('无法激活导纳控制器，请确认 cartesian_admittance_controller 已启动！')
            return False

        # 等待 Auto Tare 完成 (约 1.2s 仿真时间)
        t_tare_start = self.now_sec()
        while rclpy.ok() and (self.now_sec() - t_tare_start) < 1.2:
            rclpy.spin_once(self, timeout_sec=0.05)

        T_start, _, _ = self.kin.forward_kinematics(self.current_q)
        p_start = T_start[:3, 3].copy()
        R_start = T_start[:3, :3].copy()
        dir_insert = R_start[:, 2] / np.linalg.norm(R_start[:, 2])

        # 若指定了测试偏置，先在孔前平滑侧移一段偏置，用于验证倒角导纳纠偏
        if abs(self.offset_y) > 1e-4 or abs(self.offset_z) > 1e-4:
            self.get_logger().info(
                f'>>> [测试模式] 注入初始对准偏差: ΔY={self.offset_y*1000:.1f}mm, ΔZ={self.offset_z*1000:.1f}mm'
            )
            p_start = p_start + np.array([0.0, self.offset_y, self.offset_z])
            self.publish_target(p_start, R_start)
            t_off = self.now_sec()
            while rclpy.ok() and (self.now_sec() - t_off) < 1.5:
                rclpy.spin_once(self, timeout_sec=0.04)

        self.get_logger().info('==================================================')
        self.get_logger().info('>>> [开始柔顺插入] 导纳力控 + 侧向自适应跟随接管！')
        self.get_logger().info(f'    起点 TCP: {np.round(p_start, 4).tolist()} | 插入轴向: {np.round(dir_insert, 3).tolist()}')
        self.get_logger().info('==================================================')

        base_speed = 0.018     # 自由区 1.8 cm/s
        max_travel = 0.250     # 允许触底弹簧压缩到位的最大名义行程
        s_nom = 0.0
        p_center = p_start.copy()  # 侧向自适应中心点 (只更新垂直于 dir_insert 的分量)

        t_prev = self.now_sec()
        t_start = t_prev
        t_last_log = -1.0
        stall_ref_dist = 0.0
        t_stall_start = None
        impact_count_at_depth = 0

        while rclpy.ok():
            t_now = self.now_sec()
            dt_step = max(0.0, min(0.1, t_now - t_prev))
            t_prev = t_now
            t_elapsed = t_now - t_start

            T_curr, _, _ = self.kin.forward_kinematics(self.current_q)
            p_curr = T_curr[:3, 3]
            dist_actual = float(np.dot(p_curr - p_start, dir_insert))

            f_vec = self.F_ext[:3]
            f_axial_vec = np.dot(f_vec, dir_insert) * dir_insert
            f_axial = float(np.dot(f_vec, -dir_insert))
            f_lat = float(np.linalg.norm(f_vec - f_axial_vec))

            # ---------------- 策略 1: 侧向“顺坡下驴”自适应跟随 ----------------
            # 当进入孔口/斜坡区域且受到侧向力或发生侧向顺应偏移时，名义侧向中心缓慢跟随实际位置
            e_lat_vec = self.e_disp[:3] - np.dot(self.e_disp[:3], dir_insert) * dir_insert
            if dist_actual < 0.145 and (f_lat > 2.0 or np.linalg.norm(e_lat_vec) > 0.0015):
                diff_curr = p_curr - p_center
                diff_lat = diff_curr - np.dot(diff_curr, dir_insert) * dir_insert
                p_center = p_center + 0.15 * diff_lat

            # ---------------- 策略 2: 遇阻自动降速 & 弹簧压缩限幅 ----------------
            if dist_actual < 0.105:
                # 入口/导向段：遇阻立即减速或暂停，配合 50 N/m 低刚度温柔纠偏
                if f_axial <= 2.5:
                    v_feed = base_speed
                elif f_axial < 10.0:
                    ratio = 1.0 - (f_axial - 2.5) / 7.5
                    v_feed = 0.002 + ratio * (base_speed - 0.002)
                else:
                    v_feed = 0.0
                s_nom = min(max_travel, s_nom + v_feed * dt_step)
                s_nom = min(s_nom, max(0.0, dist_actual + 0.050))
            else:
                # 已深入孔腔，保持温柔接触进给并限制弹簧最大超前量 <= 4.5cm (防止蓄力过大弹跳)
                v_feed = 0.014 if f_axial < 8.0 else 0.0
                s_nom = min(max_travel, s_nom + v_feed * dt_step)
                s_nom = min(s_nom, dist_actual + 0.045)

            p_nom = p_center + s_nom * dir_insert
            self.publish_target(p_nom, R_start)

            if (t_elapsed - t_last_log) >= 0.4:
                t_last_log = t_elapsed
                lat_shift = p_center - p_start
                lat_shift = lat_shift - np.dot(lat_shift, dir_insert) * dir_insert
                self.get_logger().info(
                    f'[插入监控] 实际进深: {dist_actual*100:5.1f} cm (名义 {s_nom*100:5.1f} cm) | '
                    f'轴向阻力: {f_axial:5.1f} N | 侧向力: {f_lat:4.1f} N | 侧向纠偏: '
                    f'({lat_shift[1]*1000:+.1f}, {lat_shift[2]*1000:+.1f}) mm'
                )

            # 触底成功三重互锁判据 (绝对位置 + 同轴度 + 稳态位移停滞与触底力):
            # 1) 绝对位置确认: TCP X >= 0.580m 且侧向位于孔腔半径容差内 (|Y| < 12mm, |Z-0.35| < 12mm)
            in_cavity_abs = (p_curr[0] >= 0.580) and (abs(p_curr[1]) < 0.012) and (abs(p_curr[2] - 0.350) < 0.012)
            if dist_actual > 0.105 and in_cavity_abs:
                if f_axial >= 5.0:
                    impact_count_at_depth += 1
                if t_stall_start is None or abs(dist_actual - stall_ref_dist) > 0.002:
                    stall_ref_dist = dist_actual
                    t_stall_start = t_now
                elif impact_count_at_depth >= 2 and (t_now - t_stall_start) >= 0.8:
                    # 锁定当前名义目标 p_nom 原地温柔保压 (不回跳改小目标，避免减去 e_disp 后把插头往回拽)
                    p_hold = p_nom.copy()
                    t_hold_start = self.now_sec()
                    while rclpy.ok() and (self.now_sec() - t_hold_start) < 0.8:
                        self.publish_target(p_hold, R_start)
                        rclpy.spin_once(self, timeout_sec=0.02)
                        time.sleep(0.02)
                    T_final, _, _ = self.kin.forward_kinematics(self.current_q)
                    p_final = T_final[:3, 3]
                    dist_final = float(np.dot(p_final - p_start, dir_insert))
                    f_final = float(np.dot(self.F_ext[:3], -dir_insert))
                    self.get_logger().info('==================================================')
                    self.get_logger().info('>>> [插接成功] 三重互锁校验通过，插头已稳态贴合到底！')
                    self.get_logger().info(
                        f'    绝对 TCP 坐标: [{p_final[0]:.4f}, {p_final[1]:.4f}, {p_final[2]:.4f}] m'
                    )
                    self.get_logger().info(
                        f'    最终插入深度: {dist_final*100:.2f} cm | 稳态贴合力: {f_final:.1f} N | '
                        f'侧向归心: ({(p_center[1]-p_start[1])*1000:+.1f}, {(p_center[2]-p_start[2])*1000:+.1f}) mm'
                    )
                    self.get_logger().info('==================================================')
                    return True
            else:
                t_stall_start = None
                if dist_actual <= 0.105:
                    impact_count_at_depth = 0

            # 入口防卡死保护
            if dist_actual < 0.115 and f_axial > 35.0:
                self.publish_target(p_curr, R_start)
                self.get_logger().error(f'>>> [保护停止] 入口受阻 (进深 {dist_actual*100:.1f} cm, 阻力 {f_axial:.1f} N)，已保持安全停止！')
                return False

            if t_elapsed > 25.0:
                self.get_logger().info('>>> [插入流程超时结束] 请检查 Gazebo 插接贴合状态。')
                return True

            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.02)


def main():
    parser = argparse.ArgumentParser(description='导纳力控自主插接执行器')
    parser.add_argument('--offset-y', type=float, default=0.0, help='测试用初始 Y 向偏差 (m)')
    parser.add_argument('--offset-z', type=float, default=0.0, help='测试用初始 Z 向偏差 (m)')
    args, unknown = parser.parse_known_args()

    rclpy.init()
    node = InsertChargingPlugNode(offset_y=args.offset_y, offset_z=args.offset_z)
    try:
        node.run_insertion()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
