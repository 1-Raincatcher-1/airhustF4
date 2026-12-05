#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""假视觉节点（mock）：不加载模型、不用 OpenCV，只提供同样的两个服务。

用途：队友没有 ultralytics / 没训模型时，用它先把状态机调通。
    接口和真节点完全一致，调通后换成 vision_node.py 即可，代码不用改。

用法：
    rosrun mission_vision mock_vision.py _label:=qianwen
    rosrun mission_vision mock_vision.py _label:=pangu _fail_times:=3

参数：
    ~label        假装解出来的二维码内容（默认 qianwen）
    ~fail_times   前几次 decode_qr 故意失败（模拟"机身还在晃"），默认 2
    ~pad_x        三个 pad 的 x（local 坐标），默认 15.0
    ~pad_ys       三个 pad 的 y（local 坐标），默认 [2.0, 0.0, -2.0]
    ~conf         假装检测到的置信度，默认 0.92
"""

import rospy
from std_srvs.srv import Trigger, TriggerResponse

from mission_vision.srv import FindPad, FindPadResponse


class MockVision(object):
    def __init__(self):
        self.label = str(rospy.get_param("~label", "qianwen")).strip().lower()
        self.fail_times = int(rospy.get_param("~fail_times", 2))
        self.pad_x = float(rospy.get_param("~pad_x", 15.0))
        self.pad_ys = [float(v) for v in rospy.get_param("~pad_ys", [2.0, 0.0, -2.0])]
        self.conf = float(rospy.get_param("~conf", 0.92))
        self.calls = 0

        rospy.Service("/vision/decode_qr", Trigger, self.srv_decode_qr)
        rospy.Service("/vision/find_pad", FindPad, self.srv_find_pad)
        rospy.loginfo("[mock] 就绪：label=%s，pad_x=%.1f，pad_ys=%s",
                      self.label, self.pad_x, self.pad_ys)
        rospy.loginfo("[mock] 注意：这是假数据，不会真的识别图像")

    def srv_decode_qr(self, _req):
        self.calls += 1
        if self.calls <= self.fail_times:
            rospy.logwarn("[mock] 第 %d 次解码 -> 失败（模拟机身晃动）", self.calls)
            return TriggerResponse(success=False, message="")
        rospy.loginfo("[mock] 解码 -> %s", self.label)
        return TriggerResponse(success=True, message=self.label)

    def srv_find_pad(self, req):
        want = (req.label or "").strip().lower()
        if want != self.label:
            msg = "[mock] 画面里没有 %s（我是 %s）" % (want, self.label)
            rospy.logwarn(msg)
            return FindPadResponse(found=False, message=msg)

        # 假装目标就在最后一个 pad 位置（让状态机能走完整流程）
        x = self.pad_x
        y = self.pad_ys[-1] if self.pad_ys else 0.0
        rospy.loginfo("[mock] 找到 %s -> (%.2f, %.2f) conf=%.2f", want, x, y, self.conf)
        return FindPadResponse(found=True, x=x, y=y, confidence=self.conf,
                               detected=want,
                               message="[mock] %s at (%.2f, %.2f)" % (want, x, y))


def main():
    rospy.init_node("mock_vision")
    MockVision()
    rospy.spin()


if __name__ == "__main__":
    main()
