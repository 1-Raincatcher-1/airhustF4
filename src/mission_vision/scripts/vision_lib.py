#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""视觉工具库（纯函数，不依赖 ROS，方便单测）。

包含三件事：
  1. decode_qr    —— 二维码解码
  2. PadDetector  —— YOLO 检测 pad，输出类别 + 框中心
  3. pixel_to_body / body_to_world —— 像素坐标换算成世界坐标
"""

import math
import os

import cv2
import numpy as np


# --------------------------------------------------------------------------
# 二维码
# --------------------------------------------------------------------------
class QrDecoder(object):
    def __init__(self):
        self._det = cv2.QRCodeDetector()

    def decode(self, bgr):
        """返回字符串，解不出返回空串。"""
        if bgr is None:
            return ""
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        # 先试多码
        try:
            ok, texts, points, _ = self._det.detectAndDecodeMulti(gray)
            if ok and texts:
                for t in texts:
                    if t and t.strip():
                        return t.strip()
        except Exception:
            pass

        # 再试单码
        try:
            text, points, _ = self._det.detectAndDecode(gray)
            if text and text.strip():
                return text.strip()
        except Exception:
            pass
        return ""


# --------------------------------------------------------------------------
# YOLO 检测
# --------------------------------------------------------------------------
class PadDetector(object):
    def __init__(self, weights, conf=0.25, iou=0.45, imgsz=512):
        from ultralytics import YOLO          # 延迟导入，没装时错误更清楚
        if not os.path.exists(weights):
            raise FileNotFoundError("找不到权重文件：%s" % weights)
        self.model = YOLO(weights)
        self.conf = conf
        self.iou = iou
        self.imgsz = imgsz
        self.names = self.model.names

    def detect(self, bgr):
        """返回 [{'name','conf','box','center'}, ...]，center 是像素坐标。"""
        if bgr is None:
            return []
        r = self.model.predict(bgr, conf=self.conf, iou=self.iou,
                               imgsz=self.imgsz, verbose=False)[0]
        out = []
        for b in r.boxes:
            x1, y1, x2, y2 = [float(v) for v in b.xyxy[0]]
            cid = int(b.cls[0])
            out.append({
                'name': self.names.get(cid, str(cid)),
                'conf': float(b.conf[0]),
                'box': (x1, y1, x2, y2),
                'center': ((x1 + x2) / 2.0, (y1 + y2) / 2.0),
            })
        return out


def annotate(bgr, dets, qr_text=""):
    """把检测结果画在图上（调试用）。"""
    canvas = bgr.copy()
    for d in dets:
        x1, y1, x2, y2 = [int(v) for v in d['box']]
        cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 200, 0), 2)
        label = "%s %.2f" % (d['name'], d['conf'])
        cv2.putText(canvas, label, (x1, max(y1 - 6, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 0), 2)
    if qr_text:
        cv2.putText(canvas, "QR: " + qr_text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return canvas


# --------------------------------------------------------------------------
# 坐标换算
# --------------------------------------------------------------------------
def focal_from_fov(width, hfov_deg):
    """拿不到 camera_info 时，用水平视场角估算焦距（像素）。"""
    hfov = math.radians(hfov_deg)
    return (width / 2.0) / math.tan(hfov / 2.0)


def pixel_to_body(u, v, w, h, fx, fy, alt, sign_x=-1.0, sign_y=-1.0):
    """像素坐标 → 机身水平偏移（米）。

    返回 (bx, by)：
        bx = 机身前后（+ 为机头方向）
        by = 机身左右（+ 为左）

    符号 sign_x / sign_y 由相机安装方向决定，**第一次必须实测校准**。
    默认按"下视相机、光轴朝下、机头方向为图像上方"：
        u 向右 → 机身右侧（by 负）
        v 向下 → 机身后方（bx 负）
    """
    if fx <= 0 or fy <= 0:
        return 0.0, 0.0
    dx_pix = u - w / 2.0
    dy_pix = v - h / 2.0
    bx = sign_y * dy_pix / fy * alt
    by = sign_x * dx_pix / fx * alt
    return bx, by


def body_to_world(bx, by, x, y, yaw):
    """机身偏移 + 当前位姿 → 世界坐标（ENU，yaw 从 +x 轴逆时针）。"""
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + bx * c - by * s
    wy = y + bx * s + by * c
    return wx, wy


def pixel_to_world(u, v, w, h, fx, fy, alt, x, y, yaw,
                   sign_x=-1.0, sign_y=-1.0):
    bx, by = pixel_to_body(u, v, w, h, fx, fy, alt, sign_x, sign_y)
    return body_to_world(bx, by, x, y, yaw)


# --------------------------------------------------------------------------
# 自测（不启动 ROS 也能跑）
# --------------------------------------------------------------------------
if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        print("用法: python vision_lib.py <图片路径> [best.pt]")
        sys.exit(1)
    img = cv2.imread(sys.argv[1])
    print("图像尺寸:", None if img is None else img.shape)
    print("QR:", repr(QrDecoder().decode(img)))
    if len(sys.argv) >= 3:
        det = PadDetector(sys.argv[2])
        for d in det.detect(img):
            print(d)
