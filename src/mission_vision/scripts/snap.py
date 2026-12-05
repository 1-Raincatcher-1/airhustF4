#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""抓几张下视相机图，存到本地（调试/造数据用）。

用法：
    rosrun mission_vision snap.py _count:=10 _out:=shot
    rosrun mission_vision snap.py _topic:=/usb_cam/image_raw _interval:=0.5

产出：
    shot_000.png shot_001.png ...
"""

import os

import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


def main():
    rospy.init_node("snap")

    topic = rospy.get_param("~topic", "")
    count = int(rospy.get_param("~count", 5))
    interval = float(rospy.get_param("~interval", 0.5))
    out = rospy.get_param("~out", "shot")

    if not topic:
        # 自动找一个图像话题
        for _ in range(20):
            for name, typ in rospy.get_published_topics():
                if typ == "sensor_msgs/Image":
                    topic = name
                    break
            if topic:
                break
            rospy.sleep(0.5)
    if not topic:
        rospy.logerr("没找到图像话题，用 _topic:= 指定")
        return

    rospy.loginfo("抓图话题: %s", topic)
    bridge = CvBridge()
    saved = 0
    for i in range(count):
        try:
            msg = rospy.wait_for_message(topic, Image, timeout=5.0)
        except rospy.ROSException:
            rospy.logwarn("第 %d 张超时", i)
            continue
        img = bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        path = os.path.abspath("%s_%03d.png" % (out, saved))
        cv2.imwrite(path, img)
        rospy.loginfo("保存 %s  (%dx%d)", path, img.shape[1], img.shape[0])
        saved += 1
        rospy.sleep(interval)

    rospy.loginfo("共保存 %d 张", saved)


if __name__ == "__main__":
    main()
