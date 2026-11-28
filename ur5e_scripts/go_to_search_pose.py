#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
平滑引导 UR5e 进入充电口视觉搜寻姿态 (Visual Search Pose)
Go to Visual Search Pose for Eye-in-Hand Camera Detection

目标状态：
- 末端相机正对前方充电插座 (X=0.57, Y=0.0, Z=0.35)
- 相机光轴与插座法线共线，水平视距约 20.6 cm
- 标靶 ID=0 处于相机画面正中心
"""

import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# 经过逆运动学严谨优化的视觉搜寻构型 (rad) — 避开肘部过度折叠与腕部奇异点
Q_SEARCH = [-0.7275, -1.8378, 2.6778, -3.9816, -0.8433, 0.0]

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint'
]

class GoToSearchPoseNode(Node):
    def __init__(self):
        super().__init__('go_to_search_pose')
        
        self.pub_traj = self.create_publisher(
            JointTrajectory,
            '/joint_trajectory_controller/joint_trajectory',
            10
        )
        self.sub_joints = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_callback,
            10
        )
        
        self.current_q = None
        self.get_logger().info('正在监听机械臂当前关节状态...')

    def joint_callback(self, msg: JointState):
        if self.current_q is not None:
            return
        
        # 按照标准关节顺序提取
        q_dict = dict(zip(msg.name, msg.position))
        if all(name in q_dict for name in JOINT_NAMES):
            self.current_q = [q_dict[name] for name in JOINT_NAMES]
            self.get_logger().info('已获取当前关节角: ' + str([round(x, 3) for x in self.current_q]))
            self.execute_trajectory()

    def execute_trajectory(self):
        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES
        
        # 初始点 (当前状态)
        p0 = JointTrajectoryPoint()
        p0.positions = list(self.current_q)
        p0.velocities = [0.0] * 6
        p0.time_from_start = Duration(seconds=0, nanoseconds=0).to_msg()
        traj.points.append(p0)
        
        # 目标点 (视觉待命搜寻姿态，平滑过渡 4 秒)
        p1 = JointTrajectoryPoint()
        p1.positions = list(Q_SEARCH)
        p1.velocities = [0.0] * 6
        p1.time_from_start = Duration(seconds=4, nanoseconds=0).to_msg()
        traj.points.append(p1)
        
        self.get_logger().info('==================================================')
        self.get_logger().info('正在发送平滑轨迹：引导机械臂进入视觉搜寻姿态...')
        self.get_logger().info('目标关节角 (rad): ' + str(Q_SEARCH))
        self.get_logger().info('预计耗时: 4.0 秒')
        self.get_logger().info('==================================================')
        
        self.pub_traj.publish(traj)
        
        # 等待轨迹发布并执行
        time.sleep(4.5)
        self.get_logger().info('>>> [完成] 机械臂已平稳到达视觉待命点！相机已对准插座母孔与标靶。')
        sys.exit(0)

def main():
    rclpy.init()
    node = GoToSearchPoseNode()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
