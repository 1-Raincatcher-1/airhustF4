#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把飞机飞到一个指定点并悬停（调试用）。

用法：
    rosrun mission_vision fly_to.py _x:=5.5 _y:=-4.0 _z:=2.5
    rosrun mission_vision fly_to.py _x:=3.5 _y:=-4.0 _z:=1.2 _yaw:=0

参数：
    ~x ~y ~z      目标点（世界坐标，z 向上为正）
    ~yaw          目标机头朝向（弧度，默认保持当前）
    ~timeout      超时秒数（默认 90），到点后保持悬停
    ~prestream    切 OFFBOARD 前预推流时长（默认 2 秒）

说明：
    · 自动完成"等连接 → 预推流 → 切 OFFBOARD → 解锁 → 飞过去"
    · 到点后**继续发设定点**（不会掉下来），Ctrl+C 结束
    · 想直接飞高空避开柱子：_z:=2.5
"""

import math

import rospy
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, SetMode
from nav_msgs.msg import Odometry


IGNORE_V = (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY |
            PositionTarget.IGNORE_VZ)
IGNORE_A = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY |
            PositionTarget.IGNORE_AFZ)
MASK_POS_YAW = IGNORE_V | IGNORE_A | PositionTarget.IGNORE_YAW_RATE


class FlyTo(object):
    def __init__(self):
        rospy.init_node("fly_to")

        self.tx = float(rospy.get_param("~x", 0.0))
        self.ty = float(rospy.get_param("~y", 0.0))
        self.tz = float(rospy.get_param("~z", 1.5))
        self.yaw_cmd = float(rospy.get_param("~yaw", float("nan")))
        self.timeout = float(rospy.get_param("~timeout", 90.0))
        self.prestream = float(rospy.get_param("~prestream", 2.0))
        self.tol = float(rospy.get_param("~tol", 0.20))

        self.connected = False
        self.armed = False
        self.mode = ""
        self.pos = (0.0, 0.0, 0.0)
        self.yaw = 0.0

        self.sp_pub = rospy.Publisher("/mavros/setpoint_raw/local",
                                      PositionTarget, queue_size=10)
        rospy.Subscriber("/mavros/state", State, self.on_state, queue_size=1)
        rospy.Subscriber("/mavros/local_position/odom", Odometry,
                         self.on_odom, queue_size=1)

        rospy.loginfo("等待 MAVROS ...")
        rospy.wait_for_service("/mavros/cmd/arming", timeout=30)
        rospy.wait_for_service("/mavros/set_mode", timeout=30)
        self.arm_cli = rospy.ServiceProxy("/mavros/cmd/arming", CommandBool)
        self.mode_cli = rospy.ServiceProxy("/mavros/set_mode", SetMode)

        self.start = rospy.Time.now()
        self.last_req = rospy.Time.now()
        self.phase = "wait"
        self.timer = rospy.Timer(rospy.Duration(0.05), self.on_timer)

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

    def yaw_target(self):
        if math.isnan(self.yaw_cmd):
            return self.yaw
        return self.yaw_cmd

    def on_timer(self, _e):
        sp = PositionTarget()
        sp.header.stamp = rospy.Time.now()
        sp.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        sp.type_mask = MASK_POS_YAW
        sp.position.x, sp.position.y, sp.position.z = self.tx, self.ty, self.tz
        sp.yaw = self.yaw_target()
        self.sp_pub.publish(sp)

        now = rospy.Time.now()
        if self.phase == "wait":
            if self.connected and (now - self.start).to_sec() > self.prestream:
                self.phase = "offboard"
        elif self.phase == "offboard":
            if self.mode == "OFFBOARD":
                self.phase = "arm"
            elif (now - self.last_req).to_sec() > 1.0:
                self.last_req = now
                try:
                    self.mode_cli(custom_mode="OFFBOARD")
                except rospy.ServiceException as exc:
                    rospy.logwarn("set_mode: %s", exc)
        elif self.phase == "arm":
            if self.armed:
                self.phase = "fly"
                self.start = now
                rospy.loginfo("已解锁，飞向 (%.2f, %.2f, %.2f)", self.tx, self.ty, self.tz)
            elif (now - self.last_req).to_sec() > 1.0:
                self.last_req = now
                try:
                    self.arm_cli(True)
                except rospy.ServiceException as exc:
                    rospy.logwarn("arming: %s", exc)
        elif self.phase == "fly":
            d = math.sqrt((self.pos[0] - self.tx) ** 2 +
                          (self.pos[1] - self.ty) ** 2 +
                          (self.pos[2] - self.tz) ** 2)
            rospy.loginfo_throttle(2.0, "距离目标 %.2f m  当前(%.2f,%.2f,%.2f)",
                                   d, self.pos[0], self.pos[1], self.pos[2])
            if d < self.tol:
                self.phase = "hold"
                rospy.loginfo("✅ 到达目标点，保持悬停")
            elif (now - self.start).to_sec() > self.timeout:
                rospy.logwarn("超时未到达（距离 %.2f），继续悬停", d)
                self.phase = "hold"


def main():
    FlyTo()
    rospy.spin()


if __name__ == "__main__":
    main()
