#!/usr/bin/env python3
"""obstacle_avoider.py — 3D 라이다 점군으로 장애물을 보고 **회피 지령**을 Simulink 에 넘기는 노드

받는 것
  /wamv/sensors/lidars/lidar_wamv_sensor/points     sensor_msgs/PointCloud2   라이다 (센서 틀)
  /wamv/sensors/position/ground_truth_odometry      nav_msgs/Odometry         배 자세 (월드 ENU)
  /usv/state/goal_enu                               geometry_msgs/Point       Simulink 가 지금 쫓는 목표 (x 동, y 북)
내는 것 (10 Hz)
  /vfh/command    geometry_msgs/Twist   angular.z = 가고 싶은 **절대 방위각** (ENU, rad) · linear.x = 속력 [m/s]
  /vfh/oa_flag    std_msgs/Bool         목표까지 직진 통로가 막혔으면 true

제어는 하지 않음 — PID · 추력 · 요 제어 없음. 방위각과 속력 지령까지만 (요구조건 4-C2)

왜 점군을 직접 쓰나 — 가제보의 .../scan 은 라이다 높이(수면 위 1.8 m)의 **한 줄**이라
  차단벽 윗면 1.2 m · 돔 1.35 m 위로 지나감 (2026-12-09 실측: 벽 4 m 앞에서 scan 유효값 9 개, 점군 1650 점)
왜 기억하나 — 라이다가 높이 달려 **2 m 안쪽은 못 봄** (요구조건 7-7 절). 멀리서 본 점을 월드 좌표로 쌓아 둠

쓰기
  source /opt/ros/humble/setup.bash && python3 obstacle_avoider.py
  python3 obstacle_avoider.py --ros-args -p margin:=1.5 -p u_max:=1.0
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Bool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from avoid_core import GridPlanner, obstacle_ropes, Planner  # noqa: E402

CLOUD = '/wamv/sensors/lidars/lidar_wamv_sensor/points'
ODOM = '/wamv/sensors/position/ground_truth_odometry'


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('tp_obstacle_avoider')
        P = {'margin': 1.0, 'u_max': 1.0, 'h_min': 0.35, 'h_max': 2.5, 'range_max': 15.0,
             'lidar_x': 0.70, 'lidar_z': 1.90, 'cell': 0.30, 'memory_s': 60.0, 'near_m': 11.0, 'rate_hz': 10.0,
             'goal_timeout': 1.0, 'grid': True}
        for k, v in P.items():
            self.declare_parameter(k, v)
        g = lambda n: self.get_parameter(n).value
        self.hmin, self.hmax, self.rmax = g('h_min'), g('h_max'), g('range_max')
        self.lz = g('lidar_z')
        self.lx, self.cell, self.mem_s, self.near = g('lidar_x'), g('cell'), g('memory_s'), g('near_m')
        self.goal_to = g('goal_timeout')
        self.plan = Planner(margin=g('margin'), u_max=g('u_max'))
        #  장애물 구간 (가상경계선 안, 목표가 서쪽 종료 게이트) 에서는 격자 경로계획 — avoid_core.GridPlanner
        self.use_grid = g('grid')
        self.grid = GridPlanner(ropes=obstacle_ropes(), u_max=g('u_max'))
        self.pose = None             # (x 동, y 북, yaw ENU)
        self.R, self.pz = np.eye(3), 0.0
        self.goal, self.t_goal = None, 0.0
        self.mem = {}                # 칸 (i, j) -> 마지막으로 본 시각 — 월드 ENU 격자
        self.pub_cmd = self.create_publisher(Twist, '/vfh/command', 10)
        self.pub_flag = self.create_publisher(Bool, '/vfh/oa_flag', 10)
        self.create_subscription(PointCloud2, CLOUD, self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, ODOM, self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Point, '/usv/state/goal_enu', self.on_goal, 10)
        self.create_timer(1.0 / g('rate_hz'), self.on_timer)
        self.n, self.last_mode = 0, ''
        self.get_logger().info(f'회피기 시작 — margin {g("margin")} m · u_max {g("u_max")} m/s · '
                               f'점군 띠 — 수면 위 {self.hmin}..{self.hmax} m (월드 높이, 롤·피치 보정)')

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        w, x, y, z = q.w, q.x, q.y, q.z                    # 선체 -> 월드 회전 (롤 · 피치 포함)
        self.R = np.array([[1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
                           [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
                           [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)]])
        self.pz = m.pose.pose.position.z

    def on_goal(self, m):
        self.goal, self.t_goal = (m.x, m.y), time.monotonic()

    def on_cloud(self, m):
        if self.pose is None:
            return
        p = pc2.read_points(m, field_names=('x', 'y', 'z'), skip_nans=True)
        if not p.size:
            return
        x = np.asarray(p['x'], float); y = np.asarray(p['y'], float); z = np.asarray(p['z'], float)
        r = np.hypot(x, y)
        #  자기 선체 상자 (센서 틀 — 센서가 선체 중심보다 lidar_x 앞)
        keep = (r < self.rmax) & ~((x > -2.4 - self.lx - 0.5) & (x < 2.5 - self.lx + 0.5) & (np.abs(y) < 1.23 + 0.25))
        if not keep.any():
            return
        #  센서 틀 -> 선체 틀 -> 월드 (롤 · 피치까지 돌림). 센서 기준 높이로 자르면 배가 2° 만 숙여도
        #  10 m 앞 수면이 0.35 m 떠올라 장애물로 잡힘 (2026-12-12 VRX — 직진 여유 -1.2 m 로 늘 막힘)
        B = np.vstack([x[keep] + self.lx, y[keep], z[keep] + self.lz])
        W = self.R @ B
        px, py, yaw = self.pose
        h = W[2] + self.pz                                  # 월드 높이 — 수면이 0
        sel = (h >= self.hmin) & (h <= self.hmax)
        if not sel.any():
            return
        wx, wy = px + W[0, sel], py + W[1, sel]
        now = time.monotonic()
        for i, j in set(zip(np.round(wx / self.cell).astype(int).tolist(), np.round(wy / self.cell).astype(int).tolist())):
            self.mem[(i, j)] = now

    def on_timer(self):
        if self.pose is None or self.goal is None or time.monotonic() - self.t_goal > self.goal_to:
            return
        now = time.monotonic()
        px, py, yaw = self.pose
        cells = [k for k, t in self.mem.items() if now - t < self.mem_s
                 or (-75 < k[0] * self.cell < -25 and -50 < k[1] * self.cell < -4)]   # 장애물 구간 점은 지우지 않음
        self.mem = {k: self.mem[k] for k in cells}
        if cells:
            obs = np.array(cells, float) * self.cell
            obs = obs[np.hypot(obs[:, 0] - px, obs[:, 1] - py) < self.near]
        else:
            obs = np.zeros((0, 2))
        #  경계 안 · 목표가 경계 서쪽 끝 너머 -> 격자 계획. 본 점은 **경계 안 것 전부** (정적 장애물이라 잊지 않음)
        if self.use_grid and -71 < px < -29 and -47 < py < -7 and self.goal[0] <= -60:
            allc = np.array(list(self.mem.keys()), float) * self.cell if self.mem else np.zeros((0, 2))
            heading, u, info = self.grid.step(px, py, yaw, self.goal, allc)
            flag = True
            info['dclear'] = info.get('d_here', float('nan'))
        else:
            heading, u, flag, info = self.plan.step(px, py, yaw, self.goal, obs)
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(u), float(heading)
        self.pub_cmd.publish(cmd)
        self.pub_flag.publish(Bool(data=bool(flag)))
        self.n += 1
        if info['mode'] != self.last_mode or self.n % 50 == 0:
            self.get_logger().info(f'{info["mode"]:7s} flag {int(flag)} · 직진 여유 {info["dclear"]:.2f} m · '
                                   f'지령 {math.degrees(heading):+6.1f}° {u:.2f} m/s · 기억 {len(self.mem)} 칸 · 근처 {len(obs)} 점')
            self.last_mode = info['mode']


def main():
    rclpy.init()
    rclpy.spin(ObstacleAvoider())


if __name__ == '__main__':
    main()
