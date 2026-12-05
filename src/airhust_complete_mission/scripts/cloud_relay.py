#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 Livox 雷达的 CustomMsg 转成 PointCloud2（world 系），喂给 mission_perception。

链路：
    /livox/lidar  (livox_ros_driver2/CustomMsg, 机体系)
        ↓ 本节点：用 odom 的位姿 + 出生点偏移，转到 world 系
    /cloud_registered (sensor_msgs/PointCloud2, world)
        ↓ mission_perception（PCL 聚类）
    /perception/gate_fixed, /perception/gate_random

为什么需要它：
    mission_perception 和 FAST-LIO 都期望 /cloud_registered，
    但我们仿真里没有 FAST-LIO，只有 Livox 雷达，所以在这里做一次转换。

参数：
    ~in_topic    默认 /livox/lidar
    ~out_topic   默认 /cloud_registered
    ~spawn_x     默认 -9.5（世界系出生点）
    ~spawn_y     默认 -4.0
    ~spawn_z     默认 0.1
    ~max_range   默认 8.0（超过丢弃）
    ~min_range   默认 0.2
"""

import math

import rospy
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
import sensor_msgs.point_cloud2 as pc2
import std_msgs.msg


class CloudRelay(object):
    def __init__(self):
        self.in_topic = rospy.get_param("~in_topic", "/livox/lidar")
        self.out_topic = rospy.get_param("~out_topic", "/cloud_registered")
        self.spawn = (float(rospy.get_param("~spawn_x", -9.5)),
                      float(rospy.get_param("~spawn_y", -4.0)),
                      float(rospy.get_param("~spawn_z", 0.1)))
        self.max_r = float(rospy.get_param("~max_range", 8.0))
        self.min_r = float(rospy.get_param("~min_range", 0.2))

        self.pos = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.have_odom = False

        self.pub = rospy.Publisher(self.out_topic, PointCloud2, queue_size=1)
        rospy.Subscriber("/mavros/local_position/odom", Odometry,
                         self.on_odom, queue_size=1)
        rospy.Subscriber(self.in_topic, CustomMsg, self.on_cloud, queue_size=1)

        rospy.loginfo("[cloud_relay] %s -> %s (world 系)", self.in_topic, self.out_topic)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.pos = (p.x, p.y, p.z)
        self.yaw = math.atan2(siny, cosy)
        self.have_odom = True

    def on_cloud(self, msg):
        if not self.have_odom:
            return
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        px, py, pz = self.pos
        sx, sy, sz = self.spawn

        pts = []
        n = msg.point_num
        for i in range(n):
            p = msg.points[i]
            r = math.sqrt(p.x * p.x + p.y * p.y)
            if r < self.min_r or r > self.max_r:
                continue
            # 机体系 -> odom -> world
            ox = px + c * p.x - s * p.y
            oy = py + s * p.x + c * p.y
            oz = pz + p.z
            pts.append((ox + sx, oy + sy, oz + sz))

        header = std_msgs.msg.Header()
        header.stamp = msg.header.stamp
        header.frame_id = "world"
        cloud = pc2.create_cloud_xyz32(header, pts)
        self.pub.publish(cloud)
        rospy.loginfo_throttle(5.0, "[cloud_relay] 转发 %d 点", len(pts))


def main():
    rospy.init_node("cloud_relay")
    CloudRelay()
    rospy.spin()


if __name__ == "__main__":
    main()
