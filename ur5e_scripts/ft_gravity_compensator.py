#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
六维力传感器实时重力补偿与滤波节点 (FT Gravity Compensator) - 最小二乘标定优化版

功能：
1. 监听 TF 树 (base_link -> ft_sensor_link)，获取传感器相对于基座的实时姿态旋转矩阵 R；
2. 订阅原始力传感器话题 /ft_sensor/wrench；
3. 计算并剥离纯刚体负载自重与自重倾覆力矩：
   F_grav = R_sensor_base * G_base
   T_grav = r_com x F_grav
4. 扣除最小二乘标定得到的零点偏置 (F_bias, T_bias) 并经过一阶低通滤波平滑；
5. 发布纯净的环境外力数据话题 /ft_sensor/compensated_wrench；
6. 提供一键去皮/清零服务 /ft_sensor/tare (std_srvs/srv/Trigger)。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.parameter import Parameter
import numpy as np

import tf2_ros
from geometry_msgs.msg import WrenchStamped
from std_srvs.srv import Trigger

def quat_to_matrix(qx, qy, qz, qw):
    """四元数转 3x3 旋转矩阵 R (从传感器系到基座系，即 v_base = R * v_sensor)"""
    return np.array([
        [1.0 - 2.0*(qy*qy + qz*qz), 2.0*(qx*qy - qz*qw),       2.0*(qx*qz + qy*qw)],
        [2.0*(qx*qy + qz*qw),       1.0 - 2.0*(qx*qx + qz*qz), 2.0*(qy*qz - qx*qw)],
        [2.0*(qx*qz - qy*qw),       2.0*(qy*qz + qx*qw),       1.0 - 2.0*(qx*qx + qy*qy)]
    ], dtype=np.float64)

class FTGravityCompensator(Node):
    def __init__(self):
        super().__init__(
            'ft_gravity_compensator',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )

        # ---------------- 最小二乘标定高精度物理参数 ----------------
        self.declare_parameter('payload_mass', 0.776500)   # 标定等效质量 (kg)
        self.declare_parameter('com_x', -0.005334)         # 标定质心 X (m)
        self.declare_parameter('com_y', -0.001153)         # 标定质心 Y (m)
        self.declare_parameter('com_z', 0.054133)          # 标定质心 Z (m)
        self.declare_parameter('gravity_acc', 9.80665)
        self.declare_parameter('filter_alpha', 0.2)
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('sensor_frame', 'ft_sensor_link')

        self.mass = float(self.get_parameter('payload_mass').value)
        self.r_com = np.array([
            float(self.get_parameter('com_x').value),
            float(self.get_parameter('com_y').value),
            float(self.get_parameter('com_z').value)
        ], dtype=np.float64)
        self.g_val = float(self.get_parameter('gravity_acc').value)
        self.alpha = float(self.get_parameter('filter_alpha').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.sensor_frame = str(self.get_parameter('sensor_frame').value)

        # 标定出的基座参考系等效重力矢量与零点偏置 (SVD 标定结果)
        self.G_base = np.array([-0.194640, 0.963103, -7.551203], dtype=np.float64)
        self.f_bias = np.array([-0.024466, -0.784460, 0.802407], dtype=np.float64)
        self.t_bias = np.array([0.055271, 0.003093, -0.013430], dtype=np.float64)

        # 滤波初值
        self.f_filtered = np.zeros(3, dtype=np.float64)
        self.t_filtered = np.zeros(3, dtype=np.float64)
        self.is_initialized = False

        # ---------------- TF 变换监听器 ----------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # ---------------- 订阅与发布 ----------------
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        self.sub_raw = self.create_subscription(
            WrenchStamped,
            '/ft_sensor/wrench',
            self.wrench_callback,
            qos
        )

        self.pub_comp = self.create_publisher(
            WrenchStamped,
            '/ft_sensor/compensated_wrench',
            10
        )

        # ---------------- 交互服务：在线去皮 (Tare) ----------------
        self.tare_srv = self.create_service(
            Trigger,
            '/ft_sensor/tare',
            self.handle_tare
        )

        self.get_logger().info('==================================================')
        self.get_logger().info('六维力实时重力补偿节点 [ft_gravity_compensator] 启动成功！')
        self.get_logger().info(f'基准坐标系: {self.base_frame} -> 传感器: {self.sensor_frame}')
        self.get_logger().info(f'充电枪等效质量: {self.mass:.4f} kg | 质心矢量: {self.r_com.tolist()}')
        self.get_logger().info(f'等效重力矢量 G_base: {self.G_base.tolist()}')
        self.get_logger().info(f'固有零偏 F_bias: {self.f_bias.tolist()} | T_bias: {self.t_bias.tolist()}')
        self.get_logger().info('输入话题: /ft_sensor/wrench')
        self.get_logger().info('输出话题: /ft_sensor/compensated_wrench (去重力真实外力)')
        self.get_logger().info('去皮服务: /ft_sensor/tare')
        self.get_logger().info('==================================================')

    def wrench_callback(self, msg: WrenchStamped):
        # 1. 提取原始高频读数
        f_raw = np.array([msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z], dtype=np.float64)
        t_raw = np.array([msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z], dtype=np.float64)

        # 2. 查询当前传感器坐标系的姿态旋转
        try:
            t = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.sensor_frame,
                rclpy.time.Time()
            )
            q = t.transform.rotation
            R_base_sensor = quat_to_matrix(q.x, q.y, q.z, q.w)
            R_sensor_base = R_base_sensor.T
        except Exception as e:
            self.get_logger().warn(f'TF lookup 失败 ({self.base_frame}->{self.sensor_frame}): {str(e)}', throttle_duration_sec=3.0)
            return

        # 3. 计算传感器自身坐标系下的重力矢量与自重力矩
        # F_grav = R_sensor_base * G_base
        f_gravity = R_sensor_base.dot(self.G_base)
        t_gravity = np.cross(self.r_com, f_gravity)

        # 4. 消除自重分量与偏置：F_ext = F_raw - F_gravity - F_bias
        f_ext = f_raw - f_gravity - self.f_bias
        t_ext = t_raw - t_gravity - self.t_bias

        # 5. 一阶低通滤波 (Exponential Smoothing)
        if not self.is_initialized:
            self.f_filtered = f_ext
            self.t_filtered = t_ext
            self.is_initialized = True
        else:
            self.f_filtered = self.alpha * f_ext + (1.0 - self.alpha) * self.f_filtered
            self.t_filtered = self.alpha * t_ext + (1.0 - self.alpha) * self.t_filtered

        # 6. 发布补偿后的外力消息
        comp_msg = WrenchStamped()
        comp_msg.header.stamp = msg.header.stamp
        comp_msg.header.frame_id = self.sensor_frame
        comp_msg.wrench.force.x = float(self.f_filtered[0])
        comp_msg.wrench.force.y = float(self.f_filtered[1])
        comp_msg.wrench.force.z = float(self.f_filtered[2])
        comp_msg.wrench.torque.x = float(self.t_filtered[0])
        comp_msg.wrench.torque.y = float(self.t_filtered[1])
        comp_msg.wrench.torque.z = float(self.t_filtered[2])

        self.pub_comp.publish(comp_msg)

    def handle_tare(self, request, response):
        """当前姿态下去皮归零服务"""
        try:
            self.f_bias = self.f_bias + self.f_filtered
            self.t_bias = self.t_bias + self.t_filtered
            self.f_filtered = np.zeros(3)
            self.t_filtered = np.zeros(3)

            response.success = True
            response.message = '去皮成功！当前力/力矩残差已全部校准归零。'
            self.get_logger().info('>>> [Tare] 传感器已执行去皮归零操作。')
        except Exception as e:
            response.success = False
            response.message = f'去皮失败: {str(e)}'

        return response

def main(args=None):
    rclpy.init(args=args)
    node = FTGravityCompensator()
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
