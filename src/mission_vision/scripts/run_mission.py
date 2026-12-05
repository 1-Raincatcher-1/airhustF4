#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""第五关视觉段：起飞 → 飞到二维码上方 → 解码 → 找对 pad → 降落。

前提：vision_node.py 已启动（提供 /vision/decode_qr 与 /vision/find_pad）。
依赖：MAVROS 已连接（roslaunch 起好仿真）。

用法：
    rosrun mission_vision mission_vision.py \
        _qr_x:=3.5 _qr_y:=-4.0 _pad_x:=5.5 "_pad_ys:=[-2.0,-4.0,-6.0]"

参数全部可在 launch 里改，见 config/vision_params.yaml。
"""

import math

import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger

from mission_vision.srv import FindPad


IGNORE_V = (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY |
            PositionTarget.IGNORE_VZ)
IGNORE_A = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ)
MASK_POS_YAW = IGNORE_V | IGNORE_A | PositionTarget.IGNORE_YAW_RATE


class MissionVision(object):
    def __init__(self):
        rospy.init_node("mission_vision")

        # ---------------- 参数 ----------------
        self.takeoff_z = float(rospy.get_param("~takeoff_z", 1.2))
        self.hold_sec = float(rospy.get_param("~hold_sec", 3.0))
        self.cruise_z = float(rospy.get_param("~cruise_z", 1.2))

        self.qr_xy = (float(rospy.get_param("~qr_x", 3.5)),
                      float(rospy.get_param("~qr_y", -4.0)))
        self.qr_z = float(rospy.get_param("~qr_z", 1.2))

        self.pad_x = float(rospy.get_param("~pad_x", 5.5))
        self.pad_ys = [float(v) for v in
                       rospy.get_param("~pad_ys", [-2.0, -4.0, -6.0])]

        # 起飞前额外飞过的航点（可选，[[x,y,z], ...]），用于从出生点直线过渡
        self.route = rospy.get_param("~route", [])

        # 降落参数
        self.correct_above = float(rospy.get_param("~correct_above", 0.60))
        self.correct_max = float(rospy.get_param("~correct_max", 0.30))
        self.descend_step = float(rospy.get_param("~descend_step", 0.15))
        self.land_z = float(rospy.get_param("~land_z", 0.12))

        # ---------------- 状态 ----------------
        self.state = "WAIT"
        self.state_t0 = rospy.Time.now()
        self.connected = False
        self.armed = False
        self.mode = ""
        self.pos = (0.0, 0.0, 0.0)
        self.yaw = 0.0

        self.target = (0.0, 0.0, self.takeoff_z)
        self.target_yaw = 0.0

        self.label = ""
        self.pad_index = 0
        self.pad_world = None
        self.route_index = 0

        # ---------------- 通信 ----------------
        self.sp_pub = rospy.Publisher("/mavros/setpoint_raw/local",
                                      PositionTarget, queue_size=10)
        self.local_pub = rospy.Publisher("/mavros/setpoint_position/local",
                                         PoseStamped, queue_size=10)
        rospy.Subscriber("/mavros/state", State, self.on_state, queue_size=1)
        rospy.Subscriber("/mavros/local_position/odom", Odometry,
                         self.on_odom, queue_size=1)

        rospy.loginfo("等待 MAVROS 服务 ...")
        rospy.wait_for_service("/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service("/mavros/set_mode", timeout=30)
        self.arm_client = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_client = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        rospy.loginfo("等待视觉服务 ...")
        rospy.wait_for_service("/vision/decode_qr", timeout=60)
        rospy.wait_for_service("/vision/find_pad", timeout=60)
        self.qr_client = rospy.ServiceProxy("/vision/decode_qr", Trigger)
        self.pad_client = rospy.ServiceProxy("/vision/find_pad", FindPad)

        # 20 Hz 主循环
        self.timer = rospy.Timer(rospy.Duration(0.05), self.on_timer)
        rospy.on_shutdown(self.on_shutdown)

    # ------------------------------------------------------------------
    def on_state(self, msg):
        self.connected = msg.connected
        self.armed = msg.armed
        self.mode = msg.mode

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pos = (p.x, p.y, p.z)
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)

    def on_shutdown(self):
        self.timer.shutdown()
        rospy.logwarn("任务结束，最后状态：%s", self.state)

    # ------------------------------------------------------------------
    def publish_setpoint(self):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.header.frame_id = "map"
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = MASK_POS_YAW
        sp.position.x = self.target[0]
        sp.position.y = self.target[1]
        sp.position.z = self.target[2]
        sp.yaw = self.target_yaw
        self.sp_pub.publish(sp)

    def elapsed(self):
        return (rospy.Time.now() - self.state_t0).to_sec()

    def goto(self, state, **log):
        rospy.loginfo(">>> %s -> %s %s", self.state, state, log or "")
        self.state = state
        self.state_t0 = rospy.Time.now()

    def dist_to(self, x, y, z=None):
        dx = self.pos[0] - x
        dy = self.pos[1] - y
        d = math.hypot(dx, dy)
        if z is not None:
            d = math.hypot(d, self.pos[2] - z)
        return d

    # ------------------------------------------------------------------
    def on_timer(self, _event):
        self.publish_setpoint()
        try:
            self.step()
        except rospy.ServiceException as exc:
            rospy.logerr_throttle(3, "服务调用失败: %s", exc)

    def step(self):
        s = self.state

        # ---------- 连接 & 预推流 ----------
        if s == "WAIT":
            if self.connected:
                self.goto("PRESTREAM")
            elif self.elapsed() > 60:
                rospy.logerr("60 秒还没连上 MAVROS，退出")
                rospy.signal_shutdown("no mavros")
            return

        if s == "PRESTREAM":
            # 先把设定点流喂饱，再切 OFFBOARD
            if self.elapsed() > 2.0:
                self.goto("SET_OFFBOARD")
            return

        if s == "SET_OFFBOARD":
            if self.mode == "OFFBOARD":
                self.goto("ARM")
                return
            if self.elapsed() > 1.0:
                self.state_t0 = rospy.Time.now()
                try:
                    self.mode_client(custom_mode="OFFBOARD")
                    rospy.loginfo_throttle(1, "请求 OFFBOARD ...")
                except rospy.ServiceException as exc:
                    rospy.logwarn("set_mode 失败: %s", exc)
            if self.elapsed() > 30:
                rospy.logerr("切 OFFBOARD 超时（检查 if_debug / 是否已在发设定点）")
                rospy.signal_shutdown("offboard timeout")
            return

        if s == "ARM":
            if self.armed:
                self.goto("TAKEOFF", z=self.takeoff_z)
                return
            if self.elapsed() > 1.0:
                self.state_t0 = rospy.Time.now()
                try:
                    self.arm_client(True)
                    rospy.loginfo_throttle(1, "请求解锁 ...")
                except rospy.ServiceException as exc:
                    rospy.logwarn("arming 失败: %s", exc)
            if self.elapsed() > 20:
                rospy.logerr("解锁超时")
                rospy.signal_shutdown("arm timeout")
            return

        # ---------- 起飞 ----------
        if s == "TAKEOFF":
            self.target = (self.pos[0], self.pos[1], self.takeoff_z)
            if abs(self.pos[2] - self.takeoff_z) < 0.15:
                self.goto("HOLD", sec=self.hold_sec)
            elif self.elapsed() > 40:
                rospy.logwarn("起飞超时，继续往下走")
                self.goto("HOLD", sec=self.hold_sec)
            return

        if s == "HOLD":
            # 悬停保持（30 分那一项）
            if self.elapsed() > self.hold_sec:
                if self.route:
                    self.goto("ROUTE")
                else:
                    self.goto("GOTO_QR")
            return

        # ---------- 可选：直线过渡航点 ----------
        if s == "ROUTE":
            if self.route_index >= len(self.route):
                self.goto("GOTO_QR")
                return
            p = self.route[self.route_index]
            self.target = (float(p[0]), float(p[1]), float(p[2]))
            if self.dist_to(*self.target) < 0.30:
                self.route_index += 1
                rospy.loginfo("航点 %d 到达", self.route_index)
            elif self.elapsed() > 25:
                self.route_index += 1
                self.state_t0 = rospy.Time.now()
            return

        # ---------- 二维码 ----------
        if s == "GOTO_QR":
            self.target = (self.qr_xy[0], self.qr_xy[1], self.qr_z)
            if self.dist_to(*self.target) < 0.25:
                self.goto("QR")
            elif self.elapsed() > 60:
                rospy.logwarn("到二维码上方超时，直接尝试解码")
                self.goto("QR")
            return

        if s == "QR":
            # 到点后先稳 2 秒：机身还在微调时图像是糊的，解码必失败
            if self.elapsed() < 2.0:
                return
            self.state_t0 = rospy.Time.now()
            resp = self.qr_client()
            if resp.success and resp.message:
                self.label = resp.message.strip().lower()
                rospy.loginfo("解出二维码：%s", self.label)
                self.pad_index = 0
                self.goto("GOTO_PAD")
                return
            rospy.logwarn("解码失败，重试")
            if self.elapsed() > 40:
                rospy.logerr("二维码解码超时；退化为默认标签 doubao")
                self.label = rospy.get_param("~fallback_label", "doubao")
                self.pad_index = 0
                self.goto("GOTO_PAD")
            return

        # ---------- 找 pad ----------
        if s == "GOTO_PAD":
            if self.pad_index >= len(self.pad_ys):
                rospy.logerr("三个 pad 都没找到 %s，任务失败", self.label)
                self.goto("LAND")
                return
            y = self.pad_ys[self.pad_index]
            self.target = (self.pad_x, y, self.cruise_z)
            if self.dist_to(*self.target) < 0.25:
                self.goto("CHECK_PAD", idx=self.pad_index, y=y)
            elif self.elapsed() > 40:
                rospy.logwarn("到 pad %d 超时，换下一个", self.pad_index)
                self.pad_index += 1
                self.goto("GOTO_PAD")
            return

        if s == "CHECK_PAD":
            if self.elapsed() < 1.2:      # 等机身稳定再拍
                return
            resp = self.pad_client(self.label)
            rospy.loginfo("[find_pad] found=%s conf=%.2f %s",
                          resp.found, resp.confidence, resp.message)
            if resp.found and resp.confidence >= 0.40:
                self.pad_world = (resp.x, resp.y)
                rospy.loginfo("找到 %s 在 (%.2f, %.2f)，准备降落",
                              self.label, resp.x, resp.y)
                self.goto("SETTLE")
            else:
                self.pad_index += 1
                self.goto("GOTO_PAD")
            return

        # ---------- 降落 ----------
        if s == "SETTLE":
            # 先稳住 1.5 秒：把姿态摆动消掉，检测才准
            self.target = (self.pad_world[0], self.pad_world[1], self.pos[2])
            if self.elapsed() > 1.5:
                self.goto("DESCEND")
            return

        if s == "DESCEND":
            if self.elapsed() > 1.0:
                self.state_t0 = rospy.Time.now()
                z = self.pos[2]

                # 关键：只有 pad 在画面里完整可见时才允许修正水平位置。
                # 太低了 pad 会占满画面，检测框中心不再等于 pad 中心，越修越偏。
                if z > self.correct_above:
                    resp = self.pad_client(self.label)
                    if resp.found and resp.confidence >= 0.5:
                        dx = max(min(resp.x - self.pad_world[0], self.correct_max),
                                 -self.correct_max)
                        dy = max(min(resp.y - self.pad_world[1], self.correct_max),
                                 -self.correct_max)
                        self.pad_world = (self.pad_world[0] + 0.6 * dx,
                                          self.pad_world[1] + 0.6 * dy)

                # 越低降得越慢
                step = self.descend_step if z > self.correct_above \
                    else self.descend_step * 0.5
                new_z = max(z - step, self.land_z)
                self.target = (self.pad_world[0], self.pad_world[1], new_z)
                rospy.loginfo("下降中 z=%.2f 目标(%.2f, %.2f)",
                              z, self.pad_world[0], self.pad_world[1])
                if new_z <= self.land_z + 0.01:
                    self.goto("LAND")
            return

        if s == "LAND":
            if self.mode != "AUTO.LAND":
                try:
                    self.mode_client(custom_mode="AUTO.LAND")
                    rospy.loginfo("请求 AUTO.LAND")
                except rospy.ServiceException as exc:
                    rospy.logwarn("切 LAND 失败: %s", exc)
            if not self.armed:
                self.goto("DONE")
            elif self.elapsed() > 30:
                rospy.logwarn("落地超时，检查是否已触地")
                self.goto("DONE")
            return

        if s == "DONE":
            rospy.loginfo_throttle(5, "任务完成 ✅  label=%s pad=%s",
                                   self.label, self.pad_world)


def main():
    MissionVision()
    rospy.spin()


if __name__ == "__main__":
    main()
