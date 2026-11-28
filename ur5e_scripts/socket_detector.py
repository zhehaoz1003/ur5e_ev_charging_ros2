#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
充电插座眼在手 (Eye-in-Hand) 视觉识别与 6-DoF 位姿解算节点
Socket Detector Node using ArUco Marker & TF2

核心功能：
1. 订阅末端 RGB 相机图像与内参矩阵 (/camera/color/image_raw & camera_info)；
2. 检测标靶 (DICT_4X4_50, ID=0) 并求解相机坐标系下的 3D 位姿 (tvec, rvec)；
3. 结合眼在手 TF 变换树，将标靶位姿转换至机械臂基座坐标系 (base_link)；
4. 根据标靶与插孔的精确相对几何偏移，计算充电母孔真实中心位姿 (charging_socket_hole)；
5. 计算孔前 10cm 预插拔待命对准点位姿 (pre_insertion_pose)；
6. 实时广播 TF 并发布 PoseStamped 供导航与规划器调用；
7. 输出带 3D 坐标轴渲染的可视化调试图像 (/charging_socket/debug_image)。
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, TransformStamped
import tf2_ros
from cv_bridge import CvBridge

import cv2
import cv2.aruco as aruco
import numpy as np

def rpy_to_matrix(r, p, y):
    cr, sr = np.cos(r), np.sin(r)
    cp, sp = np.cos(p), np.sin(p)
    cy, sy = np.cos(y), np.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx

def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2*(y**2 + z**2), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x**2 + z**2), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x**2 + y**2)]
    ])

def matrix_to_quat(R):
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

class SocketDetectorNode(Node):
    def __init__(self):
        super().__init__(
            'socket_detector',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)]
        )

        # ---------------- 参数声明 ----------------
        self.declare_parameter('marker_size', 0.08)          # 标靶边长 8cm (0.08m)
        self.declare_parameter('target_id', 0)               # 靶标 ID=0
        self.declare_parameter('hole_offset_y', -0.07)       # 插孔在标靶正下方 7.0cm (标靶局部系 Y 轴向下)
        self.declare_parameter('standoff_dist', 0.10)        # 预插入对准距离 10cm (孔前法向悬空)
        
        self.marker_size = float(self.get_parameter('marker_size').value)
        self.target_id = int(self.get_parameter('target_id').value)
        self.hole_offset_y = float(self.get_parameter('hole_offset_y').value)
        self.standoff_dist = float(self.get_parameter('standoff_dist').value)

        # ---------------- 相机与 ArUco 配置 ----------------
        self.bridge = CvBridge()
        self.aruco_dict = aruco.Dictionary_get(aruco.DICT_4X4_50)
        self.aruco_params = aruco.DetectorParameters_create()
        # 允许检测暗色面板上的亮边框反相轮廓 (适配 Gazebo 深色插座面板下的 OpenCV 4.5.4)
        self.aruco_params.detectInvertedMarker = True
        self.camera_matrix = None
        self.dist_coeffs = None

        # 滤波平滑 (平滑位姿防抖)
        self.filtered_hole_pos = None
        self.filtered_hole_quat = None
        self.filter_alpha = 0.4

        # ---------------- TF 变换监听与广播 ----------------
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # ---------------- 话题订阅与发布 ----------------
        self.sub_info = self.create_subscription(
            CameraInfo,
            '/camera/color/camera_info',
            self.camera_info_callback,
            10
        )
        self.sub_img = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )

        self.pub_hole_pose = self.create_publisher(
            PoseStamped,
            '/charging_socket/hole_pose',
            10
        )
        self.pub_pre_insert = self.create_publisher(
            PoseStamped,
            '/charging_socket/pre_insertion_pose',
            10
        )
        self.pub_debug_img = self.create_publisher(
            Image,
            '/charging_socket/debug_image',
            10
        )

        self.get_logger().info('==================================================')
        self.get_logger().info('充电插座视觉检测节点 [socket_detector] 已成功启动！')
        self.get_logger().info(f'目标字典: DICT_4X4_50 | 目标 ID: {self.target_id} | 边长: {self.marker_size}m')
        self.get_logger().info(f'几何偏置: 插孔位于标靶 Y 轴偏移 {self.hole_offset_y}m | 预插入距离: {self.standoff_dist}m')
        self.get_logger().info('==================================================')

    def camera_info_callback(self, msg: CameraInfo):
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape((3, 3))
            self.dist_coeffs = np.array(msg.d, dtype=np.float64)
            self.get_logger().info(f'>>> 已捕获相机内参矩阵: fx={self.camera_matrix[0,0]:.1f}, fy={self.camera_matrix[1,1]:.1f}')

    def image_callback(self, msg: Image):
        if self.camera_matrix is None:
            return

        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'图像格式转换异常: {str(e)}')
            return

        gray = cv2.cvtColor(cv_img, cv2.COLOR_BGR2GRAY)
        corners, ids, rejected = aruco.detectMarkers(
            gray, self.aruco_dict, parameters=self.aruco_params
        )

        detected = False
        if ids is not None and self.target_id in ids:
            idx = np.where(ids.flatten() == self.target_id)[0][0]
            marker_corner = corners[idx]

            # 1. PnP 求解相机坐标系下的 3D 位姿 (tvec, rvec)
            rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(
                [marker_corner], self.marker_size, self.camera_matrix, self.dist_coeffs
            )
            rvec = rvecs[0][0]
            tvec = tvecs[0][0]

            # 绘制 3D 坐标轴和边框 (红:X, 绿:Y, 蓝:Z)
            cv2.drawFrameAxes(cv_img, self.camera_matrix, self.dist_coeffs, rvec, tvec, 0.05)
            aruco.drawDetectedMarkers(cv_img, [marker_corner], ids)
            detected = True

            # 2. 标靶在相机坐标系下的变换矩阵 T_cam_marker
            R_cam_marker, _ = cv2.Rodrigues(rvec)
            T_cam_marker = np.eye(4)
            T_cam_marker[:3, :3] = R_cam_marker
            T_cam_marker[:3, 3] = tvec

            # 3. 监听 TF：获取基座到相机光心的变换 base_link -> camera_link_optical
            try:
                tf_base_cam = self.tf_buffer.lookup_transform(
                    'base_link',
                    msg.header.frame_id if msg.header.frame_id else 'camera_link_optical',
                    rclpy.time.Time()
                )
                t_bc = tf_base_cam.transform.translation
                q_bc = tf_base_cam.transform.rotation
                R_bc = quat_to_matrix(q_bc.x, q_bc.y, q_bc.z, q_bc.w)
                T_base_cam = np.eye(4)
                T_base_cam[:3, :3] = R_bc
                T_base_cam[:3, 3] = [t_bc.x, t_bc.y, t_bc.z]
            except Exception as e:
                self.get_logger().warn(f'TF 查询失败 (base_link -> camera): {str(e)}', throttle_duration_sec=2.0)
                return

            # 4. 闭环解算：标靶在基座坐标系下的绝对位姿 T_base_marker
            T_base_marker = T_base_cam @ T_cam_marker

            # 5. 计算插座母孔中心位姿 T_base_hole (标靶自身坐标系下 Y 轴下移 7.0cm)
            # OpenCV ArUco 局部系：Z 轴垂直板面向外指向相机，Y 轴朝上，X 轴朝右
            T_marker_hole = np.eye(4)
            T_marker_hole[1, 3] = self.hole_offset_y  # 沿标靶板面下方平移 -0.07m
            T_base_hole = T_base_marker @ T_marker_hole

            # 6. 计算预插入待命点 T_base_pre (孔前垂直退让 standoff_dist)
            # 沿标靶/孔法向量方向 (指向相机/板外方向，即 +Z 轴)
            T_hole_pre = np.eye(4)
            T_hole_pre[2, 3] = self.standoff_dist   # 朝板外悬空 10cm (+Z)
            T_base_pre = T_base_hole @ T_hole_pre

            # 7. 计算机械臂插头期望姿态 (插头 Z 轴需正对插入插孔，与标靶 Z 轴反向)
            R_plug_target = np.zeros((3, 3), dtype=np.float64)
            R_plug_target[:, 2] = -T_base_hole[:3, 2] # 插件 Z 轴深入插孔
            R_plug_target[:, 1] = -T_base_hole[:3, 1] # 插件 Y 轴垂直朝下
            R_plug_target[:, 0] = np.cross(R_plug_target[:, 1], R_plug_target[:, 2])
            quat_plug_target = matrix_to_quat(R_plug_target)

            # 8. 一阶平滑滤波
            pos_hole = T_base_hole[:3, 3]
            quat_hole = matrix_to_quat(T_base_hole[:3, :3])
            pos_pre = T_base_pre[:3, 3]
            quat_pre = quat_plug_target  # 预插入姿态使用插头对准姿态

            if self.filtered_hole_pos is None:
                self.filtered_hole_pos = pos_hole
                self.filtered_hole_quat = quat_hole
            else:
                self.filtered_hole_pos = self.filter_alpha * pos_hole + (1.0 - self.filter_alpha) * self.filtered_hole_pos
                self.filtered_hole_quat = quat_hole

            # 8. 发布 TF 动态坐标系
            now = msg.header.stamp
            self.broadcast_tf('base_link', 'charging_socket_marker', T_base_marker[:3, 3], matrix_to_quat(T_base_marker[:3, :3]), now)
            self.broadcast_tf('base_link', 'charging_socket_hole', self.filtered_hole_pos, self.filtered_hole_quat, now)
            self.broadcast_tf('base_link', 'pre_insertion_pose', pos_pre, quat_pre, now)

            # 9. 发布 PoseStamped 话题
            hole_msg = PoseStamped()
            hole_msg.header.stamp = now
            hole_msg.header.frame_id = 'base_link'
            hole_msg.pose.position.x = float(self.filtered_hole_pos[0])
            hole_msg.pose.position.y = float(self.filtered_hole_pos[1])
            hole_msg.pose.position.z = float(self.filtered_hole_pos[2])
            hole_msg.pose.orientation.x = float(self.filtered_hole_quat[0])
            hole_msg.pose.orientation.y = float(self.filtered_hole_quat[1])
            hole_msg.pose.orientation.z = float(self.filtered_hole_quat[2])
            hole_msg.pose.orientation.w = float(self.filtered_hole_quat[3])
            self.pub_hole_pose.publish(hole_msg)

            pre_msg = PoseStamped()
            pre_msg.header.stamp = now
            pre_msg.header.frame_id = 'base_link'
            pre_msg.pose.position.x = float(pos_pre[0])
            pre_msg.pose.position.y = float(pos_pre[1])
            pre_msg.pose.position.z = float(pos_pre[2])
            pre_msg.pose.orientation.x = float(quat_pre[0])
            pre_msg.pose.orientation.y = float(quat_pre[1])
            pre_msg.pose.orientation.z = float(quat_pre[2])
            pre_msg.pose.orientation.w = float(quat_pre[3])
            self.pub_pre_insert.publish(pre_msg)

            # 画面文字提示
            cv2.putText(
                cv_img,
                f"Hole: X={pos_hole[0]:.2f} Y={pos_hole[1]:.2f} Z={pos_hole[2]:.2f} m",
                (20, 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 0),
                2
            )

        # 发布调试图像
        try:
            debug_msg = self.bridge.cv2_to_imgmsg(cv_img, encoding='bgr8')
            debug_msg.header = msg.header
            self.pub_debug_img.publish(debug_msg)
        except Exception:
            pass

    def broadcast_tf(self, parent_frame, child_frame, pos, quat, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = parent_frame
        t.child_frame_id = child_frame
        t.transform.translation.x = float(pos[0])
        t.transform.translation.y = float(pos[1])
        t.transform.translation.z = float(pos[2])
        t.transform.rotation.x = float(quat[0])
        t.transform.rotation.y = float(quat[1])
        t.transform.rotation.z = float(quat[2])
        t.transform.rotation.w = float(quat[3])
        self.tf_broadcaster.sendTransform(t)

def main():
    rclpy.init()
    node = SocketDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
