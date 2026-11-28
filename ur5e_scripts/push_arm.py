#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Gazebo 机械臂末端推力/外力施加测试工具 (Push Arm Test Tool)
用于在线检验笛卡尔空间导纳控制器的受力退让与弹性回弹特性。

支持在基座大地坐标系 (Base/World Frame) 下直接施力：
  python3 push_arm.py --fx 25.0 --duration 3.0   # 沿基座正前方 (+X) 推 25N，持续 3 秒
  python3 push_arm.py --fy 25.0 --duration 3.0   # 沿基座正左方 (+Y) 推 25N，持续 3 秒
  python3 push_arm.py --fz -25.0 --duration 3.0  # 沿基座垂直向下 (-Z) 压 25N，持续 3 秒
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock
from gazebo_msgs.srv import ApplyLinkWrench
from geometry_msgs.msg import WrenchStamped
from builtin_interfaces.msg import Duration
import tf2_ros
import numpy as np
import argparse
import sys
import time

def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2*(y**2 + z**2), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x**2 + z**2), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x**2 + y**2)]
    ])

class PushArmNode(Node):
    def __init__(self):
        super().__init__('push_arm_cli')
        
        # 使用 BEST_EFFORT QoS 订阅 /clock，精确获取 Gazebo 仿真时钟
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.sub_clock = self.create_subscription(Clock, '/clock', self.clock_cb, qos)
        self.sub_comp = self.create_subscription(WrenchStamped, '/ft_sensor/compensated_wrench', self.comp_cb, 10)
        
        self.client = self.create_client(ApplyLinkWrench, '/apply_link_wrench')
        self.sim_clock = None
        self.latest_comp_wrench = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def clock_cb(self, msg):
        self.sim_clock = msg.clock

    def comp_cb(self, msg):
        self.latest_comp_wrench = msg

def main():
    parser = argparse.ArgumentParser(description='Gazebo 机械臂末端推力测试工具')
    # 修复：默认值必须全为 0.0，杜绝未传参时附带多余力导致多轴耦合受力
    parser.add_argument('--fx', type=float, default=0.0, help='基座 X 方向推力 (N，+X为前方)')
    parser.add_argument('--fy', type=float, default=0.0, help='基座 Y 方向推力 (N，+Y为左方)')
    parser.add_argument('--fz', type=float, default=0.0, help='基座 Z 方向推力 (N，-Z为向下)')
    parser.add_argument('--duration', type=float, default=3.0, help='施力持续时间 (秒)')
    parser.add_argument('--link', type=str, default='ur::ft_sensor_link', help='受力刚体 Link 名称')
    args = parser.parse_args()

    # 如果用户没有传入任何力，默认给一个提示性推力
    if args.fx == 0.0 and args.fy == 0.0 and args.fz == 0.0:
        args.fx = 25.0
        print(">>> [提示] 未指定外力分量，默认沿基座 +X 方向施加 25.0 N 推力")

    rclpy.init()
    node = PushArmNode()

    node.get_logger().info('正在连接 Gazebo /apply_link_wrench 服务并同步仿真时钟...')
    if not node.client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error('无法连接 /apply_link_wrench，请确保 Gazebo 仿真已启动！')
        node.destroy_node()
        rclpy.shutdown()
        return

    # 循环自旋直到获取到准确的 Gazebo 仿真时间
    t_start_sync = time.time()
    while (node.sim_clock is None or node.latest_comp_wrench is None) and (time.time() - t_start_sync) < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.sim_clock is None:
        node.get_logger().error('无法接收到 /clock 仿真时钟，无法保证施力时间同步！')
        node.destroy_node()
        rclpy.shutdown()
        return

    current_sim_time = node.sim_clock
    node.get_logger().info(f'>>> 已锁定 Gazebo 仿真时钟: {current_sim_time.sec}.{current_sim_time.nanosec} 秒')

    # 配置外力请求：显式使用 'world' 大地基准坐标系，实现人机直觉对齐
    req = ApplyLinkWrench.Request()
    req.link_name = args.link
    req.reference_frame = 'world'
    req.wrench.force.x = float(args.fx)
    req.wrench.force.y = float(args.fy)
    req.wrench.force.z = float(args.fz)
    
    # 核心：绑定当前的真实仿真时间戳，杜绝瞬时超时
    req.start_time = current_sim_time
    sec = int(args.duration)
    nanosec = int((args.duration - sec) * 1e9)
    req.duration = Duration(sec=sec, nanosec=nanosec)

    node.get_logger().info('==================================================')
    node.get_logger().info(f'正在向 [{args.link}] 施加大地坐标系推力:')
    node.get_logger().info(f'  Fx (基座前方): {args.fx:6.2f} N')
    node.get_logger().info(f'  Fy (基座左方): {args.fy:6.2f} N')
    node.get_logger().info(f'  Fz (垂直向上): {args.fz:6.2f} N')
    node.get_logger().info(f'  持续时间: {args.duration} 秒')
    node.get_logger().info('==================================================')

    future = node.client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)

    res = future.result()
    if res is not None and res.success:
        node.get_logger().info(f'>>> [成功] 外力已生效！持续 {args.duration} 秒。')
        node.get_logger().info('>>> 正在监测末端外力响应 (同时展示大地坐标与传感器芯片读数)...')
        
        t_monitor_end = time.time() + args.duration + 1.0
        while time.time() < t_monitor_end:
            rclpy.spin_once(node, timeout_sec=0.08)
            if node.latest_comp_wrench:
                f_s = np.array([
                    node.latest_comp_wrench.wrench.force.x,
                    node.latest_comp_wrench.wrench.force.y,
                    node.latest_comp_wrench.wrench.force.z
                ])
                # 通过 TF 将传感器读数变换回 base_link 坐标系，验证推力在大地系的真实分量
                try:
                    t_tf = node.tf_buffer.lookup_transform('base_link', 'ft_sensor_link', rclpy.time.Time())
                    q_tf = t_tf.transform.rotation
                    R_base_sensor = quat_to_rot(q_tf.x, q_tf.y, q_tf.z, q_tf.w)
                    f_base = R_base_sensor.dot(f_s)
                except Exception:
                    f_base = np.zeros(3)

                print(
                    f'\r[基座系实际力] Fx:{f_base[0]:6.1f}N, Fy:{f_base[1]:6.1f}N, Fz:{f_base[2]:6.1f}N | '
                    f'[传感器芯片读数] Fx:{f_s[0]:6.1f}N, Fy:{f_s[1]:6.1f}N, Fz:{f_s[2]:6.1f}N',
                    end='', flush=True
                )
        print('\n>>> [完成] 推力测试结束，机械臂恢复初始名义平衡姿态！')
    else:
        msg = res.status_message if res else '调用超时'
        node.get_logger().error(f'施力失败: {msg}')

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
