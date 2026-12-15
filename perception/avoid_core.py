"""avoid_core.py — 장애물회피 계획기 (ROS 없이 numpy 만). obstacle_avoider.py 가 부른다

내놓는 것은 **지령 둘**뿐 — 가고 싶은 방위각(ENU)과 속력, 그리고 "직진 통로가 막혔는가" 플래그.
PID · 추력 · 요 제어는 여기에 없다. 그것은 Simulink 가 한다 (요구조건 4-C2).

방법 (9 주차 자료 1-5 · 1-6 절에 적힌 방식을 따라 새로 짬)
  1. 직진 통로 검사 — 목표 방위로 곧장 갈 때 **선체 사각형**과 장애물 점의 최소 여유 dclear
     dclear >= margin 이면 막히지 않음 (flag 0) — Simulink 의 LOS 가 그대로 감
  2. 막혔으면 호 다발 — 낼 수 있는 선회율 21 개로 6 초를 굴려 보고, 닿는 호는 지움
     (9 주차는 1.5 m/s 로 3 초 = 4.5 m. 여기는 1.0 m/s 라 3 초면 3 m — 선체 길이 4.9 m 보다 짧아
      정면 6 m 벽에서 모든 호가 막혔음 → 6 초로 늘림, 2026-12-12 단위 시험)
  3. 남은 호에 점수 — (목표 쪽으로 향하는 정도) + 0.3 x (여유)
     전부 막혔으면 탈출 — 느린 속력으로 굴려 (여유 + 0.6 x 목표 정렬) 로 고름
  4. 지령 방위 = 고른 호에서 2 초 뒤의 선수각. 속력은 여유에 비례

좌표 — 월드 ENU (x 동, y 북, 방위각 0 = 동, 반시계 +). 선체 틀 x 앞, y 좌현
"""
import math
import numpy as np

HULL_X = (-2.4, 2.5)      # 선체 사각형 앞뒤 [m] — WAM-V 충돌 형상 (길이 4.9)
HULL_HW = 1.23            # 반폭 [m] (폭 2.46)


def ssa(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def hull_clearance(px, py, ph, obs):
    """자세 여러 개(px, py, ph: 길이 M)에서 선체 사각형과 점(obs: N x 2)의 최소 거리. 안에 들면 음수"""
    if obs.shape[0] == 0:
        return np.full(np.shape(px), np.inf)
    dx = obs[None, :, 0] - np.asarray(px)[:, None]
    dy = obs[None, :, 1] - np.asarray(py)[:, None]
    c, s = np.cos(ph)[:, None], np.sin(ph)[:, None]
    bx = c * dx + s * dy                       # 선체 틀로
    by = -s * dx + c * dy
    ox = np.maximum.reduce([HULL_X[0] - bx, np.zeros_like(bx), bx - HULL_X[1]])
    oy = np.maximum(np.abs(by) - HULL_HW, 0.0)
    d = np.hypot(ox, oy)
    inside = (ox == 0) & (oy == 0)
    d = np.where(inside, -np.minimum(np.minimum(bx - HULL_X[0], HULL_X[1] - bx), HULL_HW - np.abs(by)), d)
    return d.min(axis=1)


class Planner:
    def __init__(self, margin=1.0, u_max=1.0, r_max_deg=12.0, n_arcs=21, t_sim=6.0, n_steps=20,
                 t_ctrl=2.0, look_m=8.0, w_clear=0.3, clear_scale=3.0, slow_scale=4.0,
                 min_speed_ratio=0.3, blocked_goal_w=0.6, hysteresis=0.10, goal_tol=2.0):
        self.margin, self.u_max = margin, u_max
        self.rates = np.radians(np.linspace(-r_max_deg, r_max_deg, n_arcs))
        self.t_sim, self.n_steps, self.t_ctrl = t_sim, n_steps, t_ctrl
        self.look_m, self.w_clear, self.clear_scale, self.slow_scale = look_m, w_clear, clear_scale, slow_scale
        self.min_ratio, self.blocked_goal_w, self.hyst, self.goal_tol = min_speed_ratio, blocked_goal_w, hysteresis, goal_tol
        self.last_rate = None

    def straight_clearance(self, x, y, chi, dist):
        L = max(min(dist, self.look_m), 0.5)
        s = np.arange(0.0, L + 1e-6, 0.5)
        return float(hull_clearance(x + s * math.cos(chi), y + s * math.sin(chi), np.full(s.shape, chi), self._obs).min())

    def arcs(self, x, y, yaw, u, t_sim):
        t = np.linspace(t_sim / self.n_steps, t_sim, self.n_steps)
        R, T = np.meshgrid(self.rates, t, indexing='ij')           # 호 x 걸음
        ph = yaw + R * T
        small = np.abs(R) < 1e-6
        Rs = np.where(small, 1.0, R)
        ax = np.where(small, u * T * math.cos(yaw), (u / Rs) * (np.sin(ph) - math.sin(yaw)))
        ay = np.where(small, u * T * math.sin(yaw), -(u / Rs) * (np.cos(ph) - math.cos(yaw)))
        d = hull_clearance((x + ax).ravel(), (y + ay).ravel(), ph.ravel(), self._obs).reshape(R.shape)
        return d.min(axis=1)

    def step(self, x, y, yaw, goal, obs):
        """한 번 계획 -> (방위각 ENU, 속력, 막힘 flag, 정보 dict)"""
        self._obs = np.asarray(obs, dtype=float).reshape(-1, 2)
        gx, gy = goal
        dist = math.hypot(gx - x, gy - y)
        chi = math.atan2(gy - y, gx - x)
        if dist < self.goal_tol:
            self.last_rate = None
            return chi, 0.0, False, {'dclear': float('inf'), 'mode': 'at_goal'}
        dclear = self.straight_clearance(x, y, chi, dist)
        if dclear >= self.margin:
            self.last_rate = None
            return chi, self.u_max, False, {'dclear': dclear, 'mode': 'clear'}

        align = lambda r: np.abs(ssa_np(yaw + r * self.t_ctrl - chi)) / math.pi
        d = self.arcs(x, y, yaw, self.u_max, self.t_sim)
        ok = d >= self.margin
        if ok.any():
            score = (1 - align(self.rates)) + self.w_clear * np.clip((d - self.margin) / self.clear_scale, 0, 1)
            score = score - 1e-6 * np.abs(self.rates)
            score[~ok] = -np.inf
            k = int(np.argmax(score))
            if self.last_rate is not None:                         # 이력 — 확실히 좋을 때만 바꿈
                j = int(np.argmin(np.abs(self.rates - self.last_rate)))
                if ok[j] and score[k] < score[j] + self.hyst:
                    k = j
            u = self.u_max * (self.min_ratio + (1 - self.min_ratio) *
                              float(np.clip((d[k] - self.margin) / self.slow_scale, 0, 1)))
            mode = 'avoid'
        else:                                                      # 전부 막힘 — 느리게 굴려 봄
            d = self.arcs(x, y, yaw, self.u_max * self.min_ratio, self.t_sim)
            score = np.clip(d / self.clear_scale, -1, 1) + self.blocked_goal_w * (1 - align(self.rates))
            k = int(np.argmax(score))
            u = self.u_max * self.min_ratio
            mode = 'escape'
        self.last_rate = float(self.rates[k])
        heading = ssa(yaw + self.rates[k] * self.t_ctrl)
        return heading, u, True, {'dclear': dclear, 'mode': mode, 'rate_deg': math.degrees(self.rates[k]),
                                  'arc_clear': float(d[k])}


def ssa_np(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# =====================================================================
# 격자 경로계획 — 장애물 구간 (요구조건 3-5 "회피 경로 생성")
# =====================================================================
#  위 Planner 는 몇 초 앞만 보는 반응형이라, 차단벽 넷을 북 -> 남 -> 북 -> 남 으로 꺾어 나가는
#  미로에서는 벽 앞에서 막히기 쉬움. 여기서는 라이다가 **지금까지 본 점 전부**(기억)와
#  주어진 가상경계선으로 격자 지도를 만들고, 목표(종료 게이트)까지 최소 비용 경로를 매번 새로 구함.
#    1. 점유 — 본 점 · 경계 로프 (경계선 이탈은 실격이므로 로프를 벽으로 봄. 진입구 · 종료구만 뚫음)
#       아직 못 본 곳은 비었다고 봄 — 벽을 보는 순간 경로가 그 끝을 돌아가도록 바뀜
#    2. 거리 지도 — 가장 가까운 점유 칸까지의 거리 d (cv2.distanceTransform)
#    3. 칸 비용 — d < r_block 이면 매우 큼 (선체 반폭 1.23 + 여유), r_soft 까지는 (r_soft − d)^2 로 벌점
#       -> 통로 가운데로 감 (가장 좁은 목 8.10 m — 가운데서 양쪽 4.05 m)
#    4. 목표에서 거꾸로 Dijkstra (8 방향, scipy) -> 모든 칸의 남은 비용
#    5. 배 자리에서 남은 비용이 줄어드는 쪽으로 따라가 경로 길이 look_m 앞 점 -> 그 방위가 지령
#       방위 오차가 turn_deg 를 넘으면 u_turn 배로 늦춤 — 늦게 돌수록 원이 작아져 벽 끝을 덜 쓸음
#  모의 시험 (2026-12-15, 지도 기하로 만든 가짜 라이다 · 단순 배 모델, 진입 -> 종료 게이트)
#    선회율 상한 15 · 8 · 6 · 5 °/s(+ 점 잡음 0.2 m) 에서 최소 여유 1.91 · 1.92 · 1.81 · 1.50 m, 경계 이탈 0
#    u_turn 0.6 · 35° 로 두면 6 °/s 에서 −0.31 m (벽 끝 접촉) -> 0.4 · 25° 로 낮춤
import cv2  # noqa: E402
from scipy.sparse import coo_matrix  # noqa: E402
from scipy.sparse.csgraph import dijkstra  # noqa: E402


class GridPlanner:
    def __init__(self, box=(-78.0, -22.0, -50.0, -4.0), res=0.4, r_block=1.9, r_soft=4.0,
                 w_soft=2.0, look_m=4.0, u_max=1.0, u_turn=0.4, turn_deg=25.0, ropes=()):
        self.x0, self.x1, self.y0, self.y1 = box
        self.res = res
        self.nx = int(round((self.x1 - self.x0) / res)) + 1
        self.ny = int(round((self.y1 - self.y0) / res)) + 1
        self.r_block, self.r_soft, self.w_soft = r_block, r_soft, w_soft
        self.look_m, self.u_max, self.u_turn, self.turn = look_m, u_max, u_turn, math.radians(turn_deg)
        self.static = np.zeros((self.ny, self.nx), np.uint8)
        for (ax, ay, bx, by) in ropes:                      # 선분을 칸에 찍음
            n = int(math.hypot(bx - ax, by - ay) / (res / 2)) + 1
            for t in np.linspace(0, 1, n):
                self._mark(self.static, ax + t * (bx - ax), ay + t * (by - ay))
        #  8 방향 이웃 — (di, dj, 길이)
        self.nb = [(di, dj, math.hypot(di, dj) * res) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]

    def inside(self, x, y, pad=0.0):
        return self.x0 + pad <= x <= self.x1 - pad and self.y0 + pad <= y <= self.y1 - pad

    def _ij(self, x, y):
        return int(round((y - self.y0) / self.res)), int(round((x - self.x0) / self.res))

    def _mark(self, g, x, y):
        i, j = self._ij(x, y)
        if 0 <= i < self.ny and 0 <= j < self.nx:
            g[i, j] = 1

    def cost_map(self, obs):
        occ = self.static.copy()
        if len(obs):
            o = np.asarray(obs, float)
            i = np.round((o[:, 1] - self.y0) / self.res).astype(int)
            j = np.round((o[:, 0] - self.x0) / self.res).astype(int)
            k = (i >= 0) & (i < self.ny) & (j >= 0) & (j < self.nx)
            occ[i[k], j[k]] = 1
        d = cv2.distanceTransform((1 - occ).astype(np.uint8), cv2.DIST_L2, 5) * self.res
        c = 1.0 + self.w_soft * np.clip(self.r_soft - d, 0, None) ** 2
        c[d < self.r_block] = 1e3
        return c, d

    def cost_to_go(self, c, goal):
        n = self.ny * self.nx
        idx = np.arange(n).reshape(self.ny, self.nx)
        rows, cols, w = [], [], []
        for di, dj, L in self.nb:
            a = idx[max(0, -di):self.ny - max(0, di), max(0, -dj):self.nx - max(0, dj)]
            b = idx[max(0, di):self.ny - max(0, -di), max(0, dj):self.nx - max(0, -dj)]
            ca = c.ravel()[a.ravel()];  cb = c.ravel()[b.ravel()]
            rows.append(a.ravel());  cols.append(b.ravel());  w.append(L * 0.5 * (ca + cb))
        G = coo_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)).tocsr()
        gi, gj = self._ij(*goal)
        gi = min(max(gi, 0), self.ny - 1);  gj = min(max(gj, 0), self.nx - 1)
        return dijkstra(G, directed=True, indices=idx[gi, gj]).reshape(self.ny, self.nx)

    def path(self, D, x, y, max_len=60.0):
        i, j = self._ij(x, y)
        i = min(max(i, 0), self.ny - 1);  j = min(max(j, 0), self.nx - 1)
        pts = [(x, y)]
        for _ in range(int(max_len / self.res)):
            best, bi, bj = D[i, j], i, j
            for di, dj, _ in self.nb:
                a, b = i + di, j + dj
                if 0 <= a < self.ny and 0 <= b < self.nx and D[a, b] < best:
                    best, bi, bj = D[a, b], a, b
            if (bi, bj) == (i, j):
                break
            i, j = bi, bj
            pts.append((self.x0 + j * self.res, self.y0 + i * self.res))
        return np.array(pts)

    def step(self, x, y, yaw, goal, obs):
        """한 번 계획 -> (방위각 ENU, 속력, 정보 dict). 경로 길이 look_m 앞 점을 바라봄"""
        c, d = self.cost_map(obs)
        D = self.cost_to_go(c, goal)
        P = self.path(D, x, y)
        if len(P) < 2:
            chi = math.atan2(goal[1] - y, goal[0] - x)
            return chi, self.u_turn * self.u_max, {'mode': 'nopath', 'n': len(P), 'path': P}
        s = np.concatenate([[0], np.cumsum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))])
        k = int(np.searchsorted(s, self.look_m))
        k = min(k, len(P) - 1)
        chi = math.atan2(P[k, 1] - y, P[k, 0] - x)
        u = self.u_max if abs(ssa(chi - yaw)) < self.turn else self.u_turn * self.u_max
        i, j = self._ij(x, y)
        dc = float(d[min(max(i, 0), self.ny - 1), min(max(j, 0), self.nx - 1)])
        return chi, u, {'mode': 'grid', 'n': len(P), 'path': P, 'd_here': dc}


def obstacle_ropes():
    """가상경계선 (ENU: x 동, y 북) — 동 −70 ~ −30, 북 −46 ~ −8. 진입구 (동 −30, 북 −21 ~ −9) ·
    종료구 (동 −70, 북 −45 ~ −33) 만 뚫음. 요구조건 3-5 의 값"""
    return [(-70, -8, -30, -8), (-70, -46, -30, -46),
            (-30, -46, -30, -21), (-30, -9, -30, -8),
            (-70, -8, -70, -33), (-70, -45, -70, -46)]
