#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉节点：给队友提供两个服务。

服务（和队友的唯一接口）：
    /vision/decode_qr   (std_srvs/Trigger)   触发一次二维码解码
        → success=True, message="doubao"
    /vision/find_pad    (mission_vision/FindPad)  在画面里找指定的 pad
        → found, x, y（世界坐标）, confidence

话题（调试用）：
    /vision/debug_image (sensor_msgs/Image)  画了检测框的图
    /vision/status      (std_msgs/String)    最近一次操作的结果

用法：
    rosrun mission_vision vision_node.py _weights:=...
    roslaunch mission_vision vision.launch
"""

import math
import os
import sys
import threading

import cv2
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_lib import (QrDecoder, PadDetector, annotate, focal_from_fov,
                        pixel_to_world)          # noqa: E402

from mission_vision.srv import FindPad, FindPadResponse   # noqa: E402


class VisionNode(object):
    def __init__(self):
        self.bridge = CvBridge()

        # ---------- 参数 ----------
        self.weights = rospy.get_param("~weights", "models/best.pt")
        self.conf = float(rospy.get_param("~conf", 0.25))
        self.iou = float(rospy.get_param("~iou", 0.45))
        self.imgsz = int(rospy.get_param("~imgsz", 512))
        self.camera_topic = rospy.get_param("~camera_topic", "")
        self.fx_param = float(rospy.get_param("~fx", 0.0))
        self.fy_param = float(rospy.get_param("~fy", 0.0))
        self.hfov = float(rospy.get_param("~hfov_deg", 90.0))
        self.sign_x = float(rospy.get_param("~sign_x", -1.0))
        self.sign_y = float(rospy.get_param("~sign_y", -1.0))
        self.pub_debug = bool(rospy.get_param("~publish_debug_image", True))

        # ---------- 状态 ----------
        self.lock = threading.Lock()
        self.image = None            # 最新 BGR 图
        self.image_seq = 0
        self.pos = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.cam_info = None
        self.fx = 0.0
        self.fy = 0.0

        # ---------- 模型 ----------
        path = self.weights
        if not os.path.isabs(path):
            path = os.path.join(os.path.dirname(os.path.dirname(
                os.path.abspath(__file__))), path)
        rospy.loginfo("加载模型: %s", path)
        self.qr = QrDecoder()
        self.detector = PadDetector(path, self.conf, self.iou, self.imgsz)
        rospy.loginfo("模型类别: %s", self.detector.names)

        # ---------- 订阅 ----------
        self.odom_sub = rospy.Subscriber("/mavros/local_position/odom",
                                         Odometry, self.on_odom, queue_size=1)

        topic = self.camera_topic
        if not topic:
            topic = self.wait_for_camera_topic()
        rospy.loginfo("相机话题: %s", topic)
        self.img_sub = rospy.Subscriber(topic, Image, self.on_image, queue_size=1)

        info_topic = topic.rsplit("/", 1)[0] + "/camera_info" \
            if "/" in topic else "/camera_info"
        self.info_sub = rospy.Subscriber(info_topic, CameraInfo,
                                         self.on_info, queue_size=1)

        # ---------- 发布 ----------
        self.debug_pub = None
        if self.pub_debug:
            self.debug_pub = rospy.Publisher("/vision/debug_image", Image,
                                             queue_size=1)
        self.status_pub = rospy.Publisher("/vision/status", String, queue_size=1)

        # ---------- 服务 ----------
        rospy.Service("/vision/decode_qr", Trigger, self.srv_decode_qr)
        rospy.Service("/vision/find_pad", FindPad, self.srv_find_pad)

        rospy.loginfo("视觉节点就绪。服务：/vision/decode_qr  /vision/find_pad")

    # ------------------------------------------------------------------
    def wait_for_camera_topic(self, timeout=30.0):
        """自动找 sensor_msgs/Image 类型的话题。"""
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            best = ""
            for name, typ in rospy.get_published_topics():
                if typ != "sensor_msgs/Image":
                    continue
                low = name.lower()
                if "image" in low or "cam" in low:
                    return name
                best = best or name
            if best:
                return best
            rospy.sleep(0.5)
        rospy.logwarn("没找到图像话题，用 /usb_cam/image_raw 兜底")
        return "/usb_cam/image_raw"

    # ------------------------------------------------------------------
    def on_image(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            rospy.logwarn_throttle(5, "图像转换失败: %s", exc)
            return
        with self.lock:
            self.image = img
            self.image_seq += 1
        if self.debug_pub is not None and self.image_seq % 5 == 0:
            try:
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(img, "bgr8"))
            except Exception:
                pass

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # 四元数 → yaw
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        with self.lock:
            self.pos = (p.x, p.y, p.z)
            self.yaw = yaw

    def on_info(self, msg):
        k = msg.K
        if k[0] > 0 and k[4] > 0:
            self.cam_info = k
            self.fx, self.fy = float(k[0]), float(k[4])

    # ------------------------------------------------------------------
    def grab_fresh(self, timeout=2.0):
        """等一帧新的图（避免拿到旧帧）。"""
        with self.lock:
            seq0 = self.image_seq
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            with self.lock:
                if self.image_seq > seq0 and self.image is not None:
                    return self.image.copy()
            rospy.sleep(0.02)
        with self.lock:
            return None if self.image is None else self.image.copy()

    def ensure_focal(self, w):
        if self.fx > 0 and self.fy > 0:
            return self.fx, self.fy
        if self.fx_param > 0 and self.fy_param > 0:
            self.fx, self.fy = self.fx_param, self.fy_param
        else:
            self.fx = focal_from_fov(w, self.hfov)
            self.fy = self.fx
        rospy.loginfo("焦距用估算值: fx=%.1f fy=%.1f", self.fx, self.fy)
        return self.fx, self.fy

    def publish_status(self, text):
        self.status_pub.publish(String(data=text))
        rospy.loginfo("[vision] %s", text)

    # ------------------------------------------------------------------
    def srv_decode_qr(self, req):
        img = self.grab_fresh()
        if img is None:
            return TriggerResponse(success=False, message="没有图像")

        text = self.qr.decode(img)
        if text:
            self.publish_status("二维码: %s" % text)
            return TriggerResponse(success=True, message=text)

        # 失败 1：放大 2 倍再试（低空时码只有一百多像素，放大后好解）
        big = cv2.resize(img, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
        text = self.qr.decode(big)
        if text:
            self.publish_status("二维码(放大): %s" % text)
            return TriggerResponse(success=True, message=text)

        # 失败 2：拉高对比度再试一次
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, 0, 255,
                                  cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        text = self.qr.decode(cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR))
        if text:
            self.publish_status("二维码(二值化): %s" % text)
            return TriggerResponse(success=True, message=text)

        self.publish_status("二维码解码失败")
        return TriggerResponse(success=False, message="")

    def srv_find_pad(self, req):
        label = (req.label or "").strip().lower()
        img = self.grab_fresh()
        if img is None:
            return FindPadResponse(found=False, message="没有图像")

        dets = self.detector.detect(img)
        if self.pub_debug and dets:
            try:
                self.debug_pub.publish(
                    self.bridge.cv2_to_imgmsg(annotate(img, dets), "bgr8"))
            except Exception:
                pass

        h, w = img.shape[:2]
        want = [d for d in dets if d["name"].lower() == label]
        if not want:
            names = ",".join(sorted(set(d["name"] for d in dets))) or "无"
            msg = "画面里没有 %s（检测到: %s）" % (label or "?", names)
            self.publish_status(msg)
            return FindPadResponse(found=False, message=msg)

        # 取离画面中心最近的那个
        want.sort(key=lambda d: (d["center"][0] - w / 2.0) ** 2 +
                                 (d["center"][1] - h / 2.0) ** 2)
        best = want[0]

        fx, fy = self.ensure_focal(w)
        with self.lock:
            x, y, z = self.pos
            yaw = self.yaw

        u, v = best["center"]
        wx, wy = pixel_to_world(u, v, w, h, fx, fy, z, x, y, yaw,
                                self.sign_x, self.sign_y)
        msg = ("%s conf=%.2f 像素(%.0f,%.0f) 世界(%.2f,%.2f) 高度%.2f"
               % (best["name"], best["conf"], u, v, wx, wy, z))
        self.publish_status(msg)
        return FindPadResponse(found=True, x=wx, y=wy,
                               confidence=best["conf"],
                               detected=best["name"], message=msg)


def main():
    rospy.init_node("vision_node")
    VisionNode()
    rospy.spin()


if __name__ == "__main__":
    main()
