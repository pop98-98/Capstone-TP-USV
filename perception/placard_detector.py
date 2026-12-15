"""placard_detector.py — 도킹(구간 3) 표식 인지 노드

  카메라 한 장마다 도크 위 표식(색 + 모양)을 모두 찾고, 그중 **지정 표식**의 방위를 낸다.
  어느 베이로 들어갈지 정하는 것(베이 선택)은 Simulink 의 Stateflow BaySelect 가 한다 —
  여기는 "지정 표식이 선수 기준 몇 도에 보이는가" 하나만 낸다.

  구독  /wamv/sensors/cameras/front_camera_sensor/image_raw     sensor_msgs/Image
        /wamv/sensors/cameras/front_camera_sensor/camera_info   sensor_msgs/CameraInfo (fx · cx · fy · cy)
  발행  /tp/placard   geometry_msgs/Point
          x  지정 표식 방위 [rad] — 선수 기준, 우현 +
          y  지정 표식을 찾았나 (1 / 0)
          z  찾은 표식 수 (0 ~ 3 …)

  출발점 — 강의 제공 tp_percep.py 의 색 문턱값 (HSV 다섯 색) 과 bearing_deg 식.
  제공 see_placard.py 와 다른 점 (여기서 새로 짬)
    1) 모양 판정 — 꼭짓점 수 + 바운딩 박스 채움률 대신, **세 도형에 각각 외접시켜 본 채움률**을 견줌
         원 : 면적 / 최소 외접원,  네모 : 면적 / 최소 외접 사각형,  삼각형 : 면적 / 최소 외접 삼각형
         셋 중 가장 큰 것. 이상적이면 제 모양은 1, 나머지는 0.41 ~ 0.79 라 갈림 폭이 넓음
         (제공 판정은 12 m 밖 삼각형을 "원형" 으로 읽었음 — 05_dock_cam.log)
    2) 수평선 위만 — 판 한가운데 높이 3.0 m 가 카메라 1.6 m 보다 높아 **표식은 늘 수평선 위**.
         부표(수면 위 1 m 안팎)는 늘 아래라 색이 같아도 섞이지 않음
    3) 바다 · 벽 거르기 — 화면 폭 25 % 보다 넓거나 가로세로비가 3 을 넘는 덩어리는 버림 (도크 벽이 파랑)

  지정 표식은 파라미터 target 으로 받음 — 'green_circle' 꼴 (색_모양). run_all.sh 가 setup.m 의
  dock_target 을 읽어 넘김 (값이 한 곳에만 있게).

  실행  PYTHONNOUSERSITE=1 python3 perception/placard_detector.py --ros-args -p target:=red_triangle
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

from gate_detector import to_bgr, bearing, CAM_IMAGE, CAM_INFO

SENSOR_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                        history=HistoryPolicy.KEEP_LAST, depth=1)

#  tp_percep.py 의 다섯 색 (HSV, OpenCV 0~179)
COLORS = {
    'red':    [((0, 90, 60), (10, 255, 255)), ((170, 90, 60), (179, 255, 255))],
    'green':  [((40, 60, 40), (85, 255, 255))],
    'blue':   [((100, 90, 50), (130, 255, 255))],
    'yellow': [((22, 90, 90), (34, 255, 255))],
    'orange': [((11, 120, 120), (21, 255, 255))],
}
SHAPES = ('circle', 'square', 'triangle')
KERNEL = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))


def shape_of(c):
    """윤곽 하나 -> (모양, 세 채움률). 각 도형에 외접시킨 넓이 대비 덩어리 넓이."""
    a = cv2.contourArea(c)
    if a <= 0:
        return 'unknown', (0, 0, 0)
    (_, _), r = cv2.minEnclosingCircle(c)
    (_, _), (rw, rh), _ = cv2.minAreaRect(c)
    ok, tri = cv2.minEnclosingTriangle(c.astype(np.float32))
    f_c = a / max(math.pi * r * r, 1e-6)
    f_s = a / max(rw * rh, 1e-6)
    f_t = a / max(abs(ok), 1e-6) if ok else 0.0
    f = (f_c, f_s, f_t)
    return SHAPES[int(np.argmax(f))], f


def find_placards(bgr, cy, min_area):
    """표식 후보 전부 — [{'color','shape','u','v','area','fill'}], 왼쪽 -> 오른쪽."""
    h, w = bgr.shape[:2]
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    out = []
    for color, rngs in COLORS.items():
        mask = np.zeros((h, w), np.uint8)
        for lo, hi in rngs:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, KERNEL)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for c in cnts:
            a = cv2.contourArea(c)
            if a < min_area:
                continue
            x, y, bw, bh = cv2.boundingRect(c)
            if bw > 0.25 * w or max(bw, bh) > 3 * min(bw, bh):
                continue                        # 바다 · 수평선 · 벽 줄기
            v = y + bh / 2.0
            if v >= cy:
                continue                        # 수평선 아래 — 부표 · 물보라
            shp, f = shape_of(c)
            out.append({'color': color, 'shape': shp, 'u': x + bw / 2.0, 'v': v,
                        'area': a, 'fill': f, 'box': (x, y, bw, bh)})
    out.sort(key=lambda b: b['u'])
    return out


class PlacardDetector(Node):
    def __init__(self):
        super().__init__('tp_placard_detector')
        g = lambda k, v: self.declare_parameter(k, v).value
        self.target = g('target', 'green_circle')
        self.min_area = g('min_area', 40)       # px — 30 m 에서 1 m 도형이 약 100 px
        self.save_dir = g('save_dir', '')
        self.save_every = g('save_every', 2.0)
        self.t_color, self.t_shape = self.target.split('_', 1)
        assert self.t_color in COLORS and self.t_shape in SHAPES, f'target 꼴이 틀림: {self.target}'
        self.fx = self.cx = self.cy = None
        self.pub = self.create_publisher(Point, '/tp/placard', 10)
        self.create_subscription(CameraInfo, CAM_INFO, self.on_info, SENSOR_QOS)
        self.create_subscription(Image, CAM_IMAGE, self.on_image, SENSOR_QOS)
        self.n = self.n_ok = 0
        self.t_log = self.t_save = time.monotonic()
        if self.save_dir:
            os.makedirs(self.save_dir, exist_ok=True)
        self.get_logger().info(f'표식 인지 시작 — 지정 {self.t_color} {self.t_shape} · 최소 면적 {self.min_area} px')

    def on_info(self, m):
        self.fx, self.cx, self.cy = float(m.k[0]), float(m.k[2]), float(m.k[5])

    def on_image(self, m):
        if self.fx is None:
            return
        bgr = to_bgr(m)
        found = find_placards(bgr, self.cy, self.min_area)
        hit = [b for b in found if b['color'] == self.t_color and b['shape'] == self.t_shape]
        out = Point()
        out.z = float(len(found))
        if hit:
            b = max(hit, key=lambda b: b['area'])
            out.x = bearing(b['u'], self.fx, self.cx)
            out.y = 1.0
            self.n_ok += 1
        self.pub.publish(out)
        self.n += 1

        now = time.monotonic()
        if now - self.t_log >= 2.0:
            seen = ' | '.join(f"{b['color']} {b['shape']} {math.degrees(bearing(b['u'], self.fx, self.cx)):+.1f}°"
                              f" ({b['area']:.0f} px · 원 {b['fill'][0]:.2f} 네모 {b['fill'][1]:.2f} 세모 {b['fill'][2]:.2f})"
                              for b in found) or '표식 없음'
            s = f'지정 {math.degrees(out.x):+6.1f}°' if hit else '지정 표식 못 찾음'
            self.get_logger().info(f'{s} · 2 s 동안 {self.n} 장 중 {self.n_ok} · {seen}')
            self.n = self.n_ok = 0
            self.t_log = now
        if self.save_dir and found and now - self.t_save >= self.save_every:
            self.t_save = now
            img = bgr.copy()
            for b in found:
                x, y, bw, bh = b['box']
                on = b in hit
                cv2.rectangle(img, (x - 3, y - 3), (x + bw + 3, y + bh + 3),
                              (0, 255, 255) if on else (200, 200, 200), 2 if on else 1)
                cv2.putText(img, f"{b['color'][:3]} {b['shape'][:3]}", (x - 4, y + bh + 14),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.line(img, (0, int(self.cy)), (img.shape[1], int(self.cy)), (90, 90, 90), 1)
            cv2.imwrite(os.path.join(self.save_dir, f'placard_{time.strftime("%H%M%S")}.png'), img)


def main():
    rclpy.init()
    n = PlacardDetector()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
