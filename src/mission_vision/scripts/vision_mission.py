#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉段飞行节点：从队友的交接点开始，接管控制，飞完视觉这一段。

衔接方式：
    队友的节点（避障 + 穿门）飞到最后停在 HOLD 点 (13.6, 0, 1.2)，
    然后他的节点退出 / 停止发设定点；
    本节点检测到"只剩自己在发设定点"，就接管，执行：

        交接点 → 二维码上方 → 解码 → 找到对应 pad → 边降边对中 → AUTO.LAND

用法：
    rosrun mission_vision vision_mission.py _label_hint:=qianwen

参数：
    ~handoff_x/y/z   交接点（默认 13.6, 0.0, 1.2，和队友约定）
    ~qr_x / ~qr_y    二维码位置（默认 13.0, 0.0 —— odom 坐标）
    ~qr_z            解码高度（默认 1.3）
    ~pad_x           三个 pad 的 x（默认 15.0）
    ~pad_ys          三个 pad 的 y（默认 [2.0, 0.0, -2.0]）
    ~weights         模型路径（默认 ../models/best.pt）
    ~conf            检测阈值（默认 0.25）
    ~start_now       跳过"等队友退出"，立刻开始（调试用）
"""

import math
import os
import sys
import threading

import cv2
import rospy
from cv_bridge import CvBridge
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vision_lib import (PadDetector, QrDecoder, annotate,  # noqa: E402
                        focal_from_fov, pixel_to_world)


IGNORE_V = (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY |
            PositionTarget.IGNORE_VZ)
IGNORE_A = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ)
MASK_POS_YAW = IGNORE_V | IGNORE_A | PositionTarget.IGNORE_YAW_RATE

SP_TOPIC = "/mavros/setpoint_raw/local"


class VisionMission(object):
    def __init__(self):
        rospy.init_node("vision_mission")
        self.bridge = CvBridge()

        # ---------------- 参数 ----------------
        self.handoff = (float(rospy.get_param("~handoff_x", 13.6)),
                        float(rospy.get_param("~handoff_y", 0.0)),
                        float(rospy.get_param("~handoff_z", 1.2)))
        self.qr_xy = (float(rospy.get_param("~qr_x", 13.0)),
                      float(rospy.get_param("~qr_y", 0.0)))
        self.qr_z = float(rospy.get_param("~qr_z", 1.3))
        self.pad_x = float(rospy.get_param("~pad_x", 15.0))
        self.pad_ys = [float(v) for v in
                       rospy.get_param("~pad_ys", [2.0, 0.0, -2.0])]
        self.weights = rospy.get_param("~weights", "")
        self.conf = float(rospy.get_param("~conf", 0.25))
        self.imgsz = int(rospy.get_param("~imgsz", 512))
        self.hfov = float(rospy.get_param("~hfov_deg", 90.0))
        self.sign_x = float(rospy.get_param("~sign_x", -1.0))
        self.sign_y = float(rospy.get_param("~sign_y", -1.0))
        self.start_now = bool(rospy.get_param("~start_now", False))
        self.auto_takeoff = bool(rospy.get_param("~auto_takeoff", False))
        self.camera_topic = rospy.get_param("~camera_topic", "")

        # 降落参数
        self.correct_above = float(rospy.get_param("~correct_above", 0.60))
        self.correct_max = float(rospy.get_param("~correct_max", 0.30))
        self.descend_step = float(rospy.get_param("~descend_step", 0.15))
        self.land_z = float(rospy.get_param("~land_z", 0.12))

        # ---------------- 运行时状态 ----------------
        self.lock = threading.Lock()
        self.image = None
        self.image_seq = 0
        self.pos = (0.0, 0.0, 0.0)
        self.yaw = 0.0
        self.connected = False
        self.armed = False
        self.mode = ""
        self.fx = 0.0
        self.fy = 0.0

        self.target = self.handoff
        self.state = "WAIT"
        self.state_t0 = rospy.Time.now()

        self.label = ""
        self.pad_index = 0
        self.pad_world = None
        self.descend_z = self.handoff[2]

        # ---------------- 视觉 ----------------
        weights = self.weights
        if not weights:
            weights = os.path.join(
                os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                "models", "best.pt")
        rospy.loginfo("加载模型: %s", weights)
        self.qr = QrDecoder()
        self.detector = PadDetector(weights, self.conf, 0.45, self.imgsz)
        rospy.loginfo("模型类别: %s", self.detector.names)

        # ---------------- 通信 ----------------
        self.sp_pub = rospy.Publisher(SP_TOPIC, PositionTarget, queue_size=10)
        rospy.Subscriber("/mavros/state", State, self.on_state, queue_size=1)
        rospy.Subscriber("/mavros/local_position/odom", Odometry,
                         self.on_odom, queue_size=1)

        topic = self.camera_topic or self.find_camera_topic()
        rospy.loginfo("相机话题: %s", topic)
        rospy.Subscriber(topic, Image, self.on_image, queue_size=1)

        self.set_mode_cli = rospy.ServiceProxy("/mavros/set_mode", SetMode)
        self.arm_cli = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)

        self.timer = rospy.Timer(rospy.Duration(0.05), self.on_timer)
        rospy.loginfo("视觉段节点就绪，等待交接点 %s", str(self.handoff))

    # ------------------------------------------------------------------
    def find_camera_topic(self, timeout=20.0):
        deadline = rospy.Time.now() + rospy.Duration(timeout)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            best = ""
            for name, typ in rospy.get_published_topics():
                if typ != "sensor_msgs/Image":
                    continue
                if "image" in name.lower() or "cam" in name.lower():
                    return name
                best = best or name
            if best:
                return best
            rospy.sleep(0.5)
        return "/usb_cam/image_raw"

    def on_state(self, msg):
        self.connected = msg.connected
        self.armed = msg.armed
        self.mode = msg.mode

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        with self.lock:
            self.pos = (p.x, p.y, p.z)
            self.yaw = math.atan2(siny, cosy)

    def on_image(self, msg):
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception:
            return
        with self.lock:
            self.image = img
            self.image_seq += 1

    # ------------------------------------------------------------------
    def publisher_count(self):
        """看 /mavros/setpoint_raw/local 上有几个节点在发。

        返回：>0 数量；-1 查询失败（调用方自己决定怎么办）
        注意：不同 ROS 版本 getSystemState() 的返回结构不一样，这里做兼容。
        """
        try:
            ret = rospy.get_master().getSystemState()
        except Exception:
            return -1
        # 正常是 (code, msg, [pubs, subs, srvs])，有的环境直接返回 state
        state = ret[2] if isinstance(ret, (list, tuple)) and len(ret) == 3 else ret
        try:
            pubs = state[0]
        except Exception:
            return -1
        for entry in pubs:
            if not isinstance(entry, (list, tuple)) or len(entry) < 2:
                continue
            topic, nodes = entry[0], entry[1]
            if topic == SP_TOPIC:
                try:
                    return len(nodes)
                except Exception:
                    return -1
        return 0

    def elapsed(self):
        return (rospy.Time.now() - self.state_t0).to_sec()

    def goto(self, state, **kw):
        rospy.loginfo(">>> %s -> %s %s", self.state, state, kw or "")
        self.state = state
        self.state_t0 = rospy.Time.now()

    def dist_to(self, x, y, z=None):
        d = math.hypot(self.pos[0] - x, self.pos[1] - y)
        if z is not None:
            d = math.hypot(d, self.pos[2] - z)
        return d

    # ------------------------------------------------------------------
    def on_timer(self, _e):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.header.frame_id = "map"
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = MASK_POS_YAW
        sp.position.x, sp.position.y, sp.position.z = self.target
        sp.yaw = 0.0
        self.sp_pub.publish(sp)

        try:
            self.step()
        except rospy.ServiceException as exc:
            rospy.logerr_throttle(3, "服务调用失败: %s", exc)
        except Exception as exc:                     # 任何异常都不许打挂定时器
            rospy.logerr_throttle(3, "状态机异常（已忽略，继续运行）: %s", exc)

    # ------------------------------------------------------------------
    def step(self):
        s = self.state

        if s == "WAIT":
            if not self.connected:
                if self.elapsed() > 60:
                    rospy.logerr("MAVROS 一直没连上")
                    rospy.signal_shutdown("no mavros")
                return
            if self.auto_takeoff:
                self.goto("PRESTREAM")
            else:
                self.goto("HOLD_HANDOFF")
            return

        # ---------- 自动起飞（auto_takeoff=true 时走这条） ----------
        if s == "PRESTREAM":
            self.target = self.handoff
            if self.elapsed() > 2.0 and self.mode != "OFFBOARD":
                try:
                    self.set_mode_cli(custom_mode="OFFBOARD")
                    rospy.loginfo("请求 OFFBOARD ...")
                except rospy.ServiceException as exc:
                    rospy.logwarn("set_mode: %s", exc)
                self.state_t0 = rospy.Time.now()
            if self.mode == "OFFBOARD":
                self.goto("ARM")
            elif self.elapsed() > 30:
                rospy.logerr("切 OFFBOARD 超时")
                rospy.signal_shutdown("offboard timeout")
            return

        if s == "ARM":
            self.target = self.handoff
            if self.armed:
                self.goto("TAKEOFF")
                return
            if self.elapsed() > 1.0:
                self.state_t0 = rospy.Time.now()
                try:
                    self.arm_cli(True)
                    rospy.loginfo("请求解锁 ...")
                except rospy.ServiceException as exc:
                    rospy.logwarn("arming: %s", exc)
            if self.elapsed() > 20:
                rospy.logerr("解锁超时")
                rospy.signal_shutdown("arm timeout")
            return

        if s == "TAKEOFF":
            self.target = self.handoff
            if self.dist_to(*self.handoff) < 0.40:
                rospy.loginfo("到达交接点 %.2f m", self.dist_to(*self.handoff))
                self.goto("HOLD_HANDOFF")
            elif self.elapsed() > 90:
                rospy.logwarn("到交接点超时，继续")
                self.goto("HOLD_HANDOFF")
            return

        # ---------- 等队友飞到交接点并交出控制权 ----------
        if s == "HOLD_HANDOFF":
            self.target = self.handoff
            if self.start_now:                     # 调试模式：不等交接
                rospy.loginfo("start_now=true，立刻开始视觉段")
                self.goto("GOTO_QR")
                return
            near = self.dist_to(*self.handoff) < 0.50
            n = self.publisher_count()
            if near and n == 1:
                rospy.loginfo("交接完成（距离 %.2f m，发布者 1 个），接管控制",
                              self.dist_to(*self.handoff))
                self.goto("GOTO_QR")
            elif self.elapsed() > 240:
                rospy.logwarn("等交接超时 240 秒，强行开始")
                self.goto("GOTO_QR")
            else:
                rospy.loginfo_throttle(5, "等交接：距离 %.2f m，设定点发布者 %d 个",
                                       self.dist_to(*self.handoff), n)
            return

        # ---------- 飞到二维码上方 ----------
        if s == "GOTO_QR":
            self.target = (self.qr_xy[0], self.qr_xy[1], self.qr_z)
            if self.dist_to(*self.target) < 0.25:
                self.goto("QR")
            elif self.elapsed() > 40:
                rospy.logwarn("到二维码上方超时，直接尝试解码")
                self.goto("QR")
            return

        # ---------- 等 2 秒再解码 ----------
        if s == "QR":
            self.target = (self.qr_xy[0], self.qr_xy[1], self.qr_z)
            if self.elapsed() < 2.0:
                return
            img = self.grab()
            text = ""
            if img is not None:
                text = self.qr.decode(img)
                if not text:
                    big = cv2.resize(img, None, fx=2.0, fy=2.0,
                                     interpolation=cv2.INTER_CUBIC)
                    text = self.qr.decode(big)
            if text:
                self.label = text.strip().lower()
                rospy.loginfo("QR => %s", self.label)
                self.pad_index = 0
                self.goto("GOTO_PAD")
                return
            rospy.logwarn_throttle(1.0, "解码失败，重试")
            if self.elapsed() > 45:
                rospy.logerr("解码超时，兜底 qianwen")
                self.label = rospy.get_param("~fallback_label", "qianwen")
                self.pad_index = 0
                self.goto("GOTO_PAD")
            return

        # ---------- 逐个候选 pad ----------
        if s == "GOTO_PAD":
            if self.pad_index >= len(self.pad_ys):
                rospy.logerr("三个 pad 都找不到 %s", self.label)
                self.goto("LAND")
                return
            self.target = (self.pad_x, self.pad_ys[self.pad_index], self.qr_z)
            if self.dist_to(*self.target) < 0.25:
                self.goto("CHECK_PAD", idx=self.pad_index)
            elif self.elapsed() > 30:
                rospy.logwarn("到 pad %d 超时，换下一个", self.pad_index)
                self.pad_index += 1
                self.goto("GOTO_PAD")
            return

        if s == "CHECK_PAD":
            if self.elapsed() < 1.2:
                return
            hit = self.find_label()
            if hit is not None:
                self.pad_world = (hit[0], hit[1])
                rospy.loginfo("FOUND %s at (%.2f, %.2f) conf=%.2f",
                              self.label, hit[0], hit[1], hit[2])
                self.goto("SETTLE")
            else:
                rospy.logwarn("pad#%d 不是 %s，下一个", self.pad_index, self.label)
                self.pad_index += 1
                self.goto("GOTO_PAD")
            return

        if s == "SETTLE":
            self.target = (self.pad_world[0], self.pad_world[1],
                           max(self.pos[2], self.land_z))
            if self.elapsed() > 1.5:
                self.descend_z = max(self.pos[2], self.land_z)
                self.goto("DESCEND")
            return

        # ---------- 降落：0.6 m 以下不再修正水平位置 ----------
        if s == "DESCEND":
            if self.elapsed() > 1.0:
                self.state_t0 = rospy.Time.now()
                z = self.pos[2]
                if z > self.correct_above:
                    hit = self.find_label()
                    if hit is not None:
                        dx = max(min(hit[0] - self.pad_world[0], self.correct_max),
                                 -self.correct_max)
                        dy = max(min(hit[1] - self.pad_world[1], self.correct_max),
                                 -self.correct_max)
                        self.pad_world = (self.pad_world[0] + 0.6 * dx,
                                          self.pad_world[1] + 0.6 * dy)
                step = self.descend_step if z > self.correct_above \
                    else self.descend_step * 0.5
                self.descend_z = max(z - step, self.land_z)
                rospy.loginfo("DESCEND z=%.2f -> (%.2f,%.2f)",
                              z, self.pad_world[0], self.pad_world[1])
                if self.descend_z <= self.land_z + 0.01:
                    self.goto("LAND")
            self.target = (self.pad_world[0], self.pad_world[1], self.descend_z)
            return

        if s == "LAND":
            self.target = (self.pos[0], self.pos[1], self.land_z)
            if self.mode != "AUTO.LAND":
                try:
                    self.set_mode_cli(custom_mode="AUTO.LAND")
                    rospy.loginfo("请求 AUTO.LAND")
                except rospy.ServiceException as exc:
                    rospy.logwarn("切 LAND 失败: %s", exc)
            if not self.armed:
                self.goto("DONE")
            elif self.elapsed() > 40:
                rospy.logwarn("落地超时")
                self.goto("DONE")
            return

        if s == "DONE":
            rospy.loginfo_throttle(5.0, "任务完成 ✅ label=%s pad=%s",
                                   self.label, str(self.pad_world))

    # ------------------------------------------------------------------
    def grab(self):
        with self.lock:
            if self.image is None:
                return None
            return self.image.copy()

    def ensure_focal(self, w):
        if self.fx > 0 and self.fy > 0:
            return self.fx, self.fy
        self.fx = focal_from_fov(w, self.hfov)
        self.fy = self.fx
        rospy.loginfo("焦距用估算值 fx=%.1f", self.fx)
        return self.fx, self.fy

    def find_label(self):
        """画面里找目标 label，返回 (wx, wy, conf) 或 None。

        调试：每次都会打印"画面里看到了什么"，定位问题全靠这个。
        """
        img = self.grab()
        if img is None:
            rospy.logwarn_throttle(2, "[vision] 没有图像")
            return None
        dets = self.detector.detect(img)
        px, py, pz = self.pos
        if not dets:
            rospy.logwarn_throttle(1.0,
                                   "[vision] 位置(%.2f,%.2f) 高%.2f 画面里没有检测到任何 pad",
                                   px, py, pz)
            return None

        summary = ", ".join("%s %.2f" % (d["name"], d["conf"]) for d in dets)
        rospy.loginfo_throttle(1.0, "[vision] 位置(%.2f,%.2f) 高%.2f 检测到: %s",
                               px, py, pz, summary)

        h, w = img.shape[:2]
        want = [d for d in dets if d["name"].lower() == self.label]
        if not want:
            rospy.logwarn_throttle(1.0, "[vision] 画面里有 pad，但没有 %s", self.label)
            return None
        want.sort(key=lambda d: (d["center"][0] - w / 2.0) ** 2 +
                                 (d["center"][1] - h / 2.0) ** 2)
        best = want[0]
        if best["conf"] < 0.30:
            rospy.logwarn_throttle(1.0, "[vision] 置信度太低 %.2f", best["conf"])
            return None
        fx, fy = self.ensure_focal(w)
        with self.lock:
            x, y, z = self.pos
            yaw = self.yaw
        u, v = best["center"]
        wx, wy = pixel_to_world(u, v, w, h, fx, fy, z, x, y, yaw,
                                self.sign_x, self.sign_y)
        return wx, wy, best["conf"]


def main():
    VisionMission()
    rospy.spin()


if __name__ == "__main__":
    main()
