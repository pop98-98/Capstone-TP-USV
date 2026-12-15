"""search_detector.py — 탐색(구간 4) 부표 색 인지 노드

  카메라 한 장마다 빨강 · 초록 · 노랑 부표를 찾아 **가장 큰 덩어리 하나**를 "그 부표" 로 보고,
  그 색과 규정 5.2(6) 에 따른 **선회 방향 한 비트**를 낸다 (강의 see_search.py 와 같은 생각).
  어느 부표인지 맞추고(지도상 자리와 방위 대조) 방향을 확정하는 일은 Simulink 의 Stateflow SearchSelect 가 한다.

  구독  /wamv/sensors/cameras/front_camera_sensor/image_raw · camera_info
  발행  /tp/buoy   geometry_msgs/Point
          x  그 부표의 방위 [rad] — 선수 기준, 우현 +
          y  색 — 1 빨강 · 2 초록 · 3 노랑 · 0 못 찾음
          z  선회 방향 — +1 우현선회(시계) · −1 좌현선회(반시계) · 0 못 찾음

  출발점 — 강의 제공 see_search.py 의 규정 표(TURN) 와 "가장 큰 덩어리" 규칙, tp_percep.py 의 색 문턱값.
  더한 것
    - 수평선 아래 걸침만 — 부표 아래 끝이 수평선(cy) 아래여야 함. 도크 위 표식(수평선 위)이 섞이지 않게
    - 최소 면적 60 px — 제공 값 300 은 "정면 가까이" 기준. 선회 전에 정하려면 20 m 밖에서 봐야 함
      (20 m 에서 부표 하나가 약 150~250 px)

  실행  PYTHONNOUSERSITE=1 python3 perception/search_detector.py
"""
import math
import time

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import Point

from gate_detector import to_bgr, bearing, CAM_IMAGE, CAM_INFO

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

COLORS = {   # tp_percep.py 값 · 이름 -> (HSV 범위, 코드)
    'red':    ([((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))], 1),
    'green':  ([((40, 60, 40), (85, 255, 255))], 2),
    'yellow': ([((22, 90, 90), (34, 255, 255))], 3),
}
#  규정 5.2(6) — see_search.py 의 TURN 표 그대로. 규정이 바뀌면 이 표만 고침
TURN = {'red': +1, 'green': +1, 'yellow': -1}
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))


def find_buoys(bgr, cy, min_area):
    """세 색 덩어리 — [(색, u, 면적)], 큰 것부터. 아래 끝이 수평선 아래인 것만."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, w = bgr.shape[:2]
    out = []
    for color, (rngs, _) in COLORS.items():
        mask = np.zeros((h, w), np.uint8)
        for lo, hi in rngs:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, KERNEL)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            a = cv2.contourArea(c)
            if a < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            if bw > 0.25 * w or y + bh < cy:
                continue                       # 수평으로 뻗은 것 · 수평선 위에 뜬 것 (표식)
            out.append((color, x + bw / 2.0, a))
    out.sort(key=lambda b: -b[2])
    return out


class SearchDetector(Node):
    def __init__(self):
        super().__init__('tp_search_detector')
        self.min_area = self.declare_parameter('min_area', 60).value
        self.fx = self.cx = self.cy = None
        self.pub = self.create_publisher(Point, '/tp/buoy', 10)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Image, CAM_IMAGE, self.on_image, SENSOR_QOS)
        self.n = self.n_ok = 0
        self.t_log = time.monotonic()
        self.get_logger().info(f'탐색 부표 인지 시작 — 최소 면적 {self.min_area} px · 규정 {TURN}')

    def on_info(self, m):
        self.fx, self.cx, self.cy = float(m.k[0]), float(m.k[2]), float(m.k[5])

    def on_image(self, m):
        if self.fx is None:
            return
        found = find_buoys(to_bgr(m), self.cy, self.min_area)
        out = Point()
        if found:
            col, u, _ = found[0]
            out.x = bearing(u, self.fx, self.cx)
            out.y = float(COLORS[col][1])
            out.z = float(TURN[col])
            self.n_ok += 1
        self.pub.publish(out)
        self.n += 1
        now = time.monotonic()
        if now - self.t_log >= 2.0:
            s = ' | '.join(f'{c} {math.degrees(bearing(u, self.fx, self.cx)):+.1f}° {a:.0f} px'
                           for c, u, a in found[:3]) or '부표 없음'
            self.get_logger().info(f'2 s 동안 {self.n} 장 중 {self.n_ok} · {s}')
            self.n = self.n_ok = 0
            self.t_log = now


def main():
    rclpy.init()
    n = SearchDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
