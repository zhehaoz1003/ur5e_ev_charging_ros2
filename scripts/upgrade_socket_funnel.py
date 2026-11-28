#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
将 world_with_stuff.world 与 charging_socket/model.sdf 中的充电插座升级为：
- 真正的 45° 内凹圆台/漏斗形物理导向槽 (4块倾斜碰撞板, 低摩擦 mu=0.1)
- 28mm x 28mm 精密内腔 + 75mm 深度限位底板
- 中空亮橙色倒角视觉边框 + 深邃黑色内腔 (不再遮挡孔洞视线)
"""

import os
import re
import shutil

NEW_SOCKET_BLOCK = """    <model name='charging_socket'>
      <static>1</static>
      <!-- 位置位于机械臂正前方 X=0.57m，孔中心高度 Z=0.35m，朝向机械臂 (-X) -->
      <pose>0.57 0 0.35 0 0 0</pose>
      <link name='socket_link'>
        
        <!-- 1. 支撑立柱/底座 -->
        <visual name='stand_visual'>
          <pose>0.05 0 -0.22 0 0 0</pose>
          <geometry>
            <box><size>0.20 0.20 0.26</size></box>
          </geometry>
          <material>
            <ambient>0.2 0.2 0.22 1.0</ambient>
            <diffuse>0.3 0.3 0.33 1.0</diffuse>
          </material>
        </visual>
        <collision name='stand_collision'>
          <pose>0.05 0 -0.22 0 0 0</pose>
          <geometry>
            <box><size>0.20 0.20 0.26</size></box>
          </geometry>
        </collision>

        <!-- 2. 插座主面板 (宽18cm x 高22cm，留出中央孔洞视觉不遮挡) -->
        <visual name='faceplate_top_visual'>
          <pose>0.04 0 0.068 0 0 0</pose>
          <geometry><box><size>0.08 0.18 0.108</size></box></geometry>
          <material>
            <ambient>0.15 0.15 0.18 1.0</ambient>
            <diffuse>0.25 0.25 0.28 1.0</diffuse>
          </material>
        </visual>
        <visual name='faceplate_bottom_visual'>
          <pose>0.04 0 -0.052 0 0 0</pose>
          <geometry><box><size>0.08 0.18 0.076</size></box></geometry>
          <material>
            <ambient>0.15 0.15 0.18 1.0</ambient>
            <diffuse>0.25 0.25 0.28 1.0</diffuse>
          </material>
        </visual>
        <visual name='faceplate_left_visual'>
          <pose>0.04 0.052 0 0 0 0</pose>
          <geometry><box><size>0.08 0.076 0.028</size></box></geometry>
          <material>
            <ambient>0.15 0.15 0.18 1.0</ambient>
            <diffuse>0.25 0.25 0.28 1.0</diffuse>
          </material>
        </visual>
        <visual name='faceplate_right_visual'>
          <pose>0.04 -0.052 0 0 0 0</pose>
          <geometry><box><size>0.08 0.076 0.028</size></box></geometry>
          <material>
            <ambient>0.15 0.15 0.18 1.0</ambient>
            <diffuse>0.25 0.25 0.28 1.0</diffuse>
          </material>
        </visual>

        <!-- 3. ArUco 视觉标靶板 (位于插孔上方 7.0cm 处，朝向 -X 前方) -->
        <visual name='marker_visual'>
          <pose>-0.001 0 0.07 1.5707963 0 -1.5707963</pose>
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>0.08 0.08</size>
            </plane>
          </geometry>
          <material>
            <script>
              <uri>file:///home/zzh/.gazebo/models/charging_tag/materials/scripts</uri>
              <uri>file:///home/zzh/.gazebo/models/charging_tag/materials/textures</uri>
              <name>ChargingTag/Marker</name>
            </script>
          </material>
        </visual>

        <!-- 4. 真正的 45度内凹漏斗导向斜坡 (视觉 + 物理碰撞一体化，低摩擦软接触导入) -->
        <!-- 上倒角斜坡 -->
        <visual name='chamfer_top_visual'>
          <pose>-0.0035 0 0.0245 0 0.785398 0</pose>
          <geometry><box><size>0.020 0.056 0.010</size></box></geometry>
          <material>
            <ambient>0.95 0.45 0.05 1.0</ambient>
            <diffuse>0.95 0.50 0.10 1.0</diffuse>
          </material>
        </visual>
        <collision name='chamfer_top'>
          <pose>-0.0035 0 0.0245 0 0.785398 0</pose>
          <geometry><box><size>0.020 0.060 0.010</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>

        <!-- 下倒角斜坡 -->
        <visual name='chamfer_bottom_visual'>
          <pose>-0.0035 0 -0.0245 0 -0.785398 0</pose>
          <geometry><box><size>0.020 0.056 0.010</size></box></geometry>
          <material>
            <ambient>0.95 0.45 0.05 1.0</ambient>
            <diffuse>0.95 0.50 0.10 1.0</diffuse>
          </material>
        </visual>
        <collision name='chamfer_bottom'>
          <pose>-0.0035 0 -0.0245 0 -0.785398 0</pose>
          <geometry><box><size>0.020 0.060 0.010</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>

        <!-- 左倒角斜坡 -->
        <visual name='chamfer_left_visual'>
          <pose>-0.0035 0.0245 0 0 0 -0.785398</pose>
          <geometry><box><size>0.020 0.010 0.056</size></box></geometry>
          <material>
            <ambient>0.95 0.45 0.05 1.0</ambient>
            <diffuse>0.95 0.50 0.10 1.0</diffuse>
          </material>
        </visual>
        <collision name='chamfer_left'>
          <pose>-0.0035 0.0245 0 0 0 -0.785398</pose>
          <geometry><box><size>0.020 0.010 0.060</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>

        <!-- 右倒角斜坡 -->
        <visual name='chamfer_right_visual'>
          <pose>-0.0035 -0.0245 0 0 0 0.785398</pose>
          <geometry><box><size>0.020 0.010 0.056</size></box></geometry>
          <material>
            <ambient>0.95 0.45 0.05 1.0</ambient>
            <diffuse>0.95 0.50 0.10 1.0</diffuse>
          </material>
        </visual>
        <collision name='chamfer_right'>
          <pose>-0.0035 -0.0245 0 0 0 0.785398</pose>
          <geometry><box><size>0.020 0.010 0.060</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>

        <!-- 5. 插孔腔体内壁 (28mm x 28mm 精密导向腔，X=0.000 ~ 0.080m) -->
        <collision name='hole_top'>
          <pose>0.04 0 0.039 0 0 0</pose>
          <geometry><box><size>0.08 0.16 0.05</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>
        <collision name='hole_bottom'>
          <pose>0.04 0 -0.039 0 0 0</pose>
          <geometry><box><size>0.08 0.16 0.05</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>
        <collision name='hole_left'>
          <pose>0.04 0.039 0 0 0 0</pose>
          <geometry><box><size>0.08 0.05 0.028</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>
        <collision name='hole_right'>
          <pose>0.04 -0.039 0 0 0 0</pose>
          <geometry><box><size>0.08 0.05 0.028</size></box></geometry>
          <surface><friction><ode><mu>0.15</mu><mu2>0.15</mu2></ode></friction><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>

        <!-- 底板深层限位阻挡 (插入深度 75mm 处) -->
        <collision name='hole_backstop'>
          <pose>0.085 0 0 0 0 0</pose>
          <geometry><box><size>0.02 0.05 0.05</size></box></geometry>
          <surface><contact><ode><kp>20000.0</kp><kd>200.0</kd><min_depth>0.002</min_depth><max_vel>0.1</max_vel></ode></contact></surface>
        </collision>
        <visual name='hole_backstop_visual'>
          <pose>0.075 0 0 0 0 0</pose>
          <geometry><box><size>0.01 0.032 0.032</size></box></geometry>
          <material>
            <ambient>0.02 0.02 0.02 1.0</ambient>
            <diffuse>0.03 0.03 0.03 1.0</diffuse>
          </material>
        </visual>

      </link>
    </model>"""

world_file = "/home/zzh/ur5e_ws/src/world_with_stuff.world"
with open(world_file, "r") as f:
    text = f.read()

pattern = re.compile(r"    <model name='charging_socket'>.*?</model>", re.DOTALL)
if not pattern.search(text):
    raise RuntimeError("Could not find <model name='charging_socket'> in world_with_stuff.world!")

new_text = pattern.sub(NEW_SOCKET_BLOCK, text, count=1)
with open(world_file, "w") as f:
    f.write(new_text)

print("Successfully upgraded charging_socket in world_with_stuff.world with 45-deg concave funnel!")
