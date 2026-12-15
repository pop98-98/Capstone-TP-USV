#!/usr/bin/env python3
"""gate_detector.py — 항로추종(구간 1) · 종료 게이트(구간 7) 카메라 인지 노드

  카메라 한 장마다 빨강 · 초록 부표를 찾아 **한 쌍으로 묶고**, 그 쌍의 **중심 방위**를 낸다.
  내는 것은 방위 하나뿐이다 — 그 방위로 배를 돌리는 일(유도 · 제어)은 Simulink 가 한다 (요구조건 C2).

  구독  /wamv/sensors/cameras/front_camera_sensor/image_raw     sensor_msgs/Image
        /wamv/sensors/cameras/front_camera_sensor/camera_info   sensor_msgs/CameraInfo (fx · cx)
  발행  /tp/gate   geometry_msgs/Point
          x  게이트 중심 방위 [rad] — 선수 기준, 우현 + (Simulink 에서 psi_ref = psi + x)
          y  쌍을 찾았나 (1 / 0)
          z  두 부표 사이 화면 거리 [px] — 가까울수록 커짐 (거리 가늠)

  출발점 — 강의 제공 tp_percep.py 의 색 문턱값 (HSV) 과 bearing_deg 식을 그대로 옮겼다.
           제공되는 것은 "색 덩어리 검출" 까지. 쌍 묶기 규칙 · 쌍 고르기 · 발행은 여기서 새로 짰다.
  cv_bridge 를 쓰지 않는다 — ~/.local 의 NumPy 2 와 부딪혀 죽는 일이 있어 (7-7 절) 픽셀을 직접 읽는다.

  실행  PYTHONNOUSERSITE=1 python3 perception/gate_detector.py [--ros-args -p save_dir:=results/cam]
"""
import math
import os
import time

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Point

CAM_IMAGE = '/wamv/sensors/cameras/front_camera_sensor/image_raw'
CAM_INFO = '/wamv/sensors/cameras/front_camera_sensor/camera_info'
#  가제보 센서는 Best Effort 로 낸다 — Reliable 로 구독하면 한 장도 못 받음
SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

#  HSV 문턱값 — tp_percep.py 의 값 (OpenCV H 는 0~179, 빨강은 0 을 넘나들어 구간 둘)
COLORS = {
    'red':   [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green': [((40, 60, 40), (85, 255, 255))],
}
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def to_bgr(m):
    """sensor_msgs/Image -> BGR 배열 (rgb8 · bgr8 · rgba8 · bgra8)."""
    ch = 4 if m.encoding in ('rgba8', 'bgra8') else 3
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
    a = a.reshape(m.height, m.width, ch)
    if m.encoding.startswith('rgb'):
        return cv2.cvtColor(a, cv2.COLOR_RGBA2BGR if ch == 4 else cv2.COLOR_RGB2BGR)
    return a[:, :, :3].copy() if ch == 4 else a


def find_blobs(hsv, color, min_area):
    """한 색의 덩어리 목록 — (u, v, 면적, 위 y, 아래 y). 물결 반사 점은 열림·닫힘으로 지움."""
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for lo, hi in COLORS[color]:
        mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        out.append((x + w / 2.0, y + h / 2.0, a, y, y + h))
    return out


def bearing(u, fx, cx):
    """화면 가로 위치 -> 선수 기준 방위 [rad], 우현 +  (tp_percep.bearing_deg 와 같은 식)."""
    return math.atan2(u - cx, fx)


def pick_pair(red, grn, img_h, dv_max, ratio_max):
    """게이트 쌍 고르기 — 학생이 만들 부분 (3-1 절).

    한 쌍이 되려면
      1) 빨강이 초록보다 **오른쪽** (진행 방향에서 빨강이 우현 — 규정 5.2)
      2) 두 부표의 **아래 끝 높이가 비슷** (같은 수면 위, 같은 거리) — 화면 높이의 dv_max 안
      3) **면적이 비슷** (같은 크기의 부표가 같은 거리에) — 큰 쪽 / 작은 쪽 <= ratio_max
    그런 쌍이 여럿이면 **두 면적의 합이 가장 큰 것** = 가장 가까운 게이트 (다음에 지날 것).
    """
    best, best_s = None, 0.0
    for r in red:
        for g in grn:
            if r[0] <= g[0]:
                continue
            if abs(r[4] - g[4]) > dv_max * img_h:
                continue
            if max(r[2], g[2]) / max(min(r[2], g[2]), 1.0) > ratio_max:
                continue
            s = r[2] + g[2]
            if s > best_s:
                best, best_s = (r, g), s
    return best


class GateDetector(Node):
    def __init__(self):
        super().__init__('tp_gate_detector')
        g = lambda k, v: self.declare_parameter(k, v).value
        self.min_area = g('min_area', 60)      # px. 이보다 작은 덩어리는 버림 (먼 부표 · 물결)
        self.dv_max = g('dv_max', 0.08)        # 두 부표 아래 끝 높이차 / 화면 높이
        self.ratio_max = g('ratio_max', 4.0)   # 면적비 상한
        self.save_dir = g('save_dir', '')      # 비우면 그림을 남기지 않음
        self.save_every = g('save_every', 2.0) # s
        self.fx = self.cx = None
        self.pub = self.create_publisher(Point, '/tp/gate', 10)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Image, CAM_IMAGE, self.on_image, SENSOR_QOS)
        self.n = self.n_ok = 0
        self.t_log = self.t_save = time.monotonic()
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info(f'게이트 인지 시작 — 최소 면적 {self.min_area} px · 높이차 {self.dv_max} · 면적비 {self.ratio_max}')

    def on_info(self, m):
        self.fx, self.cx = float(m.k[0]), float(m.k[2])

    def on_image(self, m):
        if self.fx is None:
            return
        bgr = to_bgr(m)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        red = find_blobs(hsv, 'red', self.min_area)
        grn = find_blobs(hsv, 'green', self.min_area)
        pair = pick_pair(red, grn, m.height, self.dv_max, self.ratio_max)
        out = Point()
        if pair:
            r, gr = pair
            out.x = 0.5 * (bearing(r[0], self.fx, self.cx) + bearing(gr[0], self.fx, self.cx))
            out.y = 1.0
            out.z = float(r[0] - gr[0])
            self.n_ok += 1
        self.pub.publish(out)
        self.n += 1

        now = time.monotonic()
        if now - self.t_log >= 2.0:
            s = f'쌍 {math.degrees(out.x):+6.1f}° · 간격 {out.z:5.0f} px' if pair else '쌍 없음'
            self.get_logger().info(f'{s} · 빨강 {len(red)} 초록 {len(grn)} · 2 s 동안 {self.n} 장 중 쌍 {self.n_ok}')
            self.n = self.n_ok = 0
            self.t_log = now
        if self.save_dir and now - self.t_save >= self.save_every:
            self.t_save = now
            img = bgr.copy()
            for b, col in [(b, (40, 40, 230)) for b in red] + [(b, (60, 200, 60)) for b in grn]:
                cv2.circle(img, (int(b[0]), int(b[1])), 6, col, 2)
            if pair:
                u = int(self.cx + self.fx * math.tan(out.x))
                cv2.line(img, (u, 0), (u, m.height), (255, 255, 255), 1)
                cv2.line(img, (int(pair[0][0]), int(pair[0][1])), (int(pair[1][0]), int(pair[1][1])), (255, 255, 255), 2)
            cv2.putText(img, f'gate {math.degrees(out.x):+.1f} deg' if pair else 'no pair', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
            cv2.imwrite(os.path.join(self.save_dir, f'gate_{int(time.time()*10)}.png'), img)


def main():
    rclpy.init()
    n = GateDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
