# perception — ROS 2 인지 노드 (파이썬 원본)

- 하는 일은 **인지와 지령**까지 — 제어(PID · 추력 · 요 제어)는 없음. 그것은 Simulink (요구조건 4-C2)
- `run_all.sh` 가 띄움. 따로 돌릴 때는 ROS 를 먼저 소스함

```bash
source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=7 && PYTHONNOUSERSITE=1 python3 obstacle_avoider.py
```

## 파일

| 파일 | 무엇 |
|---|---|
| `obstacle_avoider.py` | ROS 2 노드 — 점군 · 오도메트리 · 목표를 받아 회피 지령을 냄 |
| `avoid_core.py` | 계획기 (numpy 만, ROS 없이 시험 가능) — 선체 사각형 여유 · 호 다발 · 점수 |
| `gate_detector.py` | ROS 2 노드 — 카메라에서 적·녹 쌍을 묶어 **게이트 중심 방위**를 냄 (구간 1 · 7) |
| `placard_detector.py` | ROS 2 노드 — 카메라에서 도크 표식(색 + 모양)을 찾아 **지정 표식의 방위**를 냄 (구간 3) |
| `search_detector.py` | ROS 2 노드 — 카메라에서 가장 큰 탐색 부표의 **색과 규정 선회 방향**을 냄 (구간 4) |

## 토픽

| 토픽 | 자료형 | 방향 | 내용 |
|---|---|---|---|
| `/wamv/sensors/lidars/lidar_wamv_sensor/points` | `sensor_msgs/PointCloud2` | 가제보 → 노드 | 3D 라이다 (센서 틀) |
| `/wamv/sensors/position/ground_truth_odometry` | `nav_msgs/Odometry` | 가제보 → 노드 | 배 자세 (월드 ENU) |
| `/usv/state/goal_enu` | `geometry_msgs/Point` | Simulink → 노드 | 지금 쫓는 웨이포인트. `x` 동 · `y` 북 |
| `/vfh/command` | `geometry_msgs/Twist` | 노드 → Simulink | `angular.z` = **절대 방위각** (ENU, rad) · `linear.x` = 속력 |
| `/vfh/oa_flag` | `std_msgs/Bool` | 노드 → Simulink | 목표까지 **직진 통로가 막혔으면** true |

- Simulink 의 `AvoidSeam` 이 받아 ENU 방위각을 NED 선수각으로 돌림. 장애물 구간(mode 5)에서 flag 가 켜지고 명령이 0.5 s 안에 왔을 때만 LOS 대신 씀

## 게이트 인지 (`gate_detector.py`) — 요구조건 3-1

| 토픽 | 자료형 | 방향 | 내용 |
|---|---|---|---|
| `/wamv/sensors/cameras/front_camera_sensor/image_raw` · `camera_info` | `sensor_msgs/Image` · `CameraInfo` | 가제보 → 노드 | 앞 카메라 (선체 중심 앞 1.0 m, 높이 1.6 m, 640 px, 반화각 40°) |
| `/tp/gate` | `geometry_msgs/Point` | 노드 → Simulink | `x` 중심 방위 [rad] 선수 기준 **우현 +** · `y` 쌍 보임 (1/0) · `z` 두 부표 화면 간격 [px] |

1. **색 덩어리** — HSV 문턱값 (강의 제공 `tp_percep.py` 의 값) → 열림·닫힘으로 물결 점 지움 → 면적 60 px 이상
2. **쌍 묶기** (여기서 새로 짠 부분)
   - 빨강이 초록보다 **오른쪽** — 진행 방향에서 빨강이 우현 (규정 5.2)
   - 두 부표의 **아래 끝 높이차** 가 화면 높이의 8 % 안 — 같은 거리의 수면 위
   - **면적비** 4 이하 — 같은 크기 부표가 같은 거리에
   - 여럿이면 **면적 합이 가장 큰 쌍** = 가장 가까운 게이트 = 다음에 지날 것
3. **중심 방위** — 두 부표 방위의 평균 `atan2(u − cx, fx)`. fx · cx 는 `camera_info` 에서 읽음 (판마다 해상도가 다름)
- Simulink `GateSeam` 이 받아 `psi_ref = psi + x` 로 씀. 단 게이트 구간(Gates · ExitGate)에서, 0.5 s 안에 온 값이고,
  지도 LOS 선수각과 35° 안일 때만. 아니면 LOS — 부표가 화면 밖으로 나간 순간에도 길을 잃지 않음
- 제공 사진으로 시험: `00_start_cam.png` → 1 번 게이트 쌍 (u 593 / 26), `01_gate_cam.png` → 바로 앞 쌍 (u 565 / 75)
- `TP_CAM_SAVE=1 bash run_all.sh` 이면 2 초마다 표시한 그림을 `results/cam/` 에 남김

## 표식 인지 (`placard_detector.py`) — 요구조건 3-3

| 토픽 | 형 | 방향 | 뜻 |
|---|---|---|---|
| 앞 카메라 `image_raw` · `camera_info` | `sensor_msgs/Image` · `CameraInfo` | 가제보 → 노드 | 게이트 인지와 같음 (cy 로 수평선 높이) |
| `/tp/placard` | `geometry_msgs/Point` | 노드 → Simulink | `x` 지정 표식 방위 [rad] 우현 + · `y` 찾음 (1/0) · `z` 찾은 표식 수 |

1. 다섯 색 (빨강 · 초록 · 파랑 · 노랑 · 주황) HSV 문턱 — 강의 `tp_percep.py` 의 값
2. 덩어리 거르기 — 수평선(cy) **위**만 (표식 판 3.0 m > 카메라 1.6 m) · 화면 폭 25 % 초과 · 가로세로비 3 초과는 버림 (바다 · 도크 벽)
3. 모양 — 넓이 ÷ 최소 외접 원 · 사각형 · 삼각형 넓이 셋 중 가장 큰 것 (`cv2.minEnclosingCircle` · `minAreaRect` · `minEnclosingTriangle`)
4. 지정 표식 — 매개변수 `target` (`색_모양`). 색과 모양이 둘 다 맞는 덩어리 중 가장 큰 것의 방위
5. 베이를 고르는 일은 하지 않음 — Simulink 몫 — `BaySelect/PlcRay` 가 한 표로 바꾸고 Stateflow `MissionFSM` 의 BayPick 영역이 확정

- `target` 은 `run_all.sh` 가 `setup.m` 의 `dock_target` 줄을 읽어 넘김
- 가제보 시험 (2026-12-12, 배를 네 자리에 놓음) — 보인 표식 모두 색 · 모양 맞음, 오인 0. 채움률은 제 모양 0.86~1.00, 다른 모양 0.43~0.82

## 탐색 부표 인지 (`search_detector.py`) — 요구조건 3-4

| 토픽 | 형 | 방향 | 뜻 |
|---|---|---|---|
| `/tp/buoy` | `geometry_msgs/Point` | 노드 → Simulink | `x` 방위 [rad] 우현 + · `y` 색 (1 빨강 · 2 초록 · 3 노랑 · 0 없음) · `z` 선회 방향 (+1 우현 · −1 좌현) |

1. 세 색 HSV → 열림 · 닫힘 → 덩어리 (최소 60 px — 20 m 밖에서 정하려고 제공 값 300 에서 낮춤)
2. 아래 끝이 수평선 아래인 것만 · 화면 폭 25 % 초과는 버림
3. 가장 큰 덩어리 = 그 부표 (`see_search.py` 와 같은 규칙) → 규정 표 `TURN` 으로 방향
4. 그 부표가 이 구간의 부표인지 맞추고 방향을 확정하는 일은 Simulink 몫 — `SearchSelect/BuoyGate` 가 한 표로 거르고 Stateflow `MissionFSM` 의 TurnPick 영역이 확정

## 회피 방법 (`obstacle_avoider.py`)

1. **점군 → 장애물 점** — 자기 선체 상자를 지우고, 점을 배의 롤·피치만큼 돌려 **월드 높이 0.35 ~ 2.5 m** 만 남김
   - 센서 기준 높이로 자르면 배가 2° 만 숙여도 10 m 앞 수면이 0.35 m 떠올라 벽으로 잡힘 (2026-12-12 VRX 에서 겪음)
   - 가제보의 `.../scan` 은 라이다 높이 한 줄이라 차단벽(윗면 1.2 m) · 돔(1.35 m) 위로 지나감
2. **기억** — 월드 ENU 0.3 m 격자에 60 s 동안 쌓음. 라이다가 높이 달려 **2 m 안쪽은 못 보기** 때문 (요구조건 7-7)
3. **직진 통로 검사** — 목표 방위로 8 m 갈 때 선체 사각형(4.9 × 2.46 m)과 점의 최소 여유. `margin` (1.0 m) 이상이면 flag 0
4. **호 다발** — 선회율 −12 ~ +12 °/s 21 개로 6 s 를 굴림. 닿는 호를 지우고 (목표 정렬 + 0.3 × 여유) 로 고름
   - 모두 막히면 0.3 배 속력으로 굴려 (여유 + 0.6 × 목표 정렬) 로 고름
5. **지령** — 고른 호의 2 s 뒤 선수각, 속력은 여유에 비례 (0.3 ~ 1.0 배)

## 장애물 구간 — 격자 경로계획 (`avoid_core.GridPlanner`, 2026-12-15)

- 배가 가상경계선 안에 있고 목표가 서쪽 끝(종료 게이트)이면 위의 호 다발 대신 이것을 씀 · flag 는 늘 1
- 기억한 점 전부 + 경계 로프 → 0.4 m 격자 → 거리 지도 → 칸 비용 (d < 1.9 m 막음, 4 m 까지 벌점) → 목표에서 Dijkstra → 4 m 앞 점 방위
- 못 본 곳은 비었다고 봄. 벽이 보이면 그 끝을 돌아가는 경로로 바뀜
- 매개변수 `grid` (기본 true) — false 면 예전 호 다발만

## 매개변수

| 이름 | 기본 | 뜻 |
|---|---|---|
| `margin` | 1.0 | 직진 통로 · 호를 지우는 선체 여유 [m] |
| `u_max` | 1.0 | 지령 속력 상한 [m/s] |
| `h_min` · `h_max` | 0.35 · 2.5 | 점군 높이 띠 (월드 기준, 수면 0) [m] |
| `memory_s` | 60 | 본 점을 기억하는 시간 [s] |

## 단위 시험 (2026-12-12)

| 상황 | 결과 |
|---|---|
| 빈 바다 | flag 0, 목표 방위 그대로 |
| 왼쪽이 막힌 벽 | flag 1, −24° (오른쪽으로) |
| 오른쪽이 막힌 벽 | flag 1, +24° (왼쪽으로) |
| 폭 8 m 통로 가운데 | flag 0, 직진 여유 2.77 m |
| 사방이 막힘 | 탈출 — 0.3 m/s |
