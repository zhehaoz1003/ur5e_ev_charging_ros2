#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import math
import time

def main():
    rclpy.init()
    node = Node("reset_arm")
    pub = node.create_publisher(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)
    time.sleep(1.0)

    traj = JointTrajectory()
    traj.joint_names = [
        "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
        "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"
    ]
    pt = JointTrajectoryPoint()
    # 强制让机械臂抬起，回到绝对安全的 Home 待机姿态 (远离奇异点，肘部在半空)
    pt.positions = [0.0, -math.pi/2, math.pi/2, -math.pi/2, -math.pi/2, 0.0]
    pt.time_from_start.sec = 3
    traj.points.append(pt)

    for _ in range(5):
        pub.publish(traj)
        time.sleep(0.1)

    print(">>> 机械臂已复位至悬空 Home 安全待机姿态！")
    time.sleep(3.0)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
