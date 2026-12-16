# 텀프로젝트 종합임무 — 해양누리공원 USV 자율 운항

- Stateflow 차트 **하나** (`Mission/MissionFSM`) 가 일곱 구간을 차례로 돌림 — 항로추종 → WP1 위치유지 → 도킹 → 탐색 → WP2 위치유지 → 장애물회피 → 종료 게이트
  - 병렬 영역 셋 — **Mission** (15 상태) · **BayPick** (베이 확정) · **TurnPick** (선회 방향 확정). 모델 안의 Stateflow 차트는 이것 하나뿐 (C1)
- GCS — `TP_gcs_tp.m`. 위성지도 위 GPS 항적 · 선체 선수방향 · Stateflow 현재 상태 · 지령 대비 실제 그래프 넷. **모니터링 전용** (D1~D3 · 4-G)
- 유도 · 제어 · 추력배분은 전부 **Simulink** — 파이썬은 인지(카메라 게이트 방위 · 라이다 회피 지령)까지만
- 추진기 셋 — `/wamv/thrusters/{left,right,bow}/thrust`

```
Guidance(LOS · 선회 · 위치유지 · 접안) -> Mission(Stateflow) -> OuterLoop(위치 P) -> InnerLoop(PI u · PI v · P–D 선수각 · 배분)
   -> Thrusters -> Gazebo (TP_1_vrx)  /  운동모델 (TP_0_offline)
perception/gate_detector.py     --/tp/gate (적·녹 쌍 중심 방위)-->  GateSeam   (게이트 구간에서만)
perception/placard_detector.py  --/tp/placard (지정 표식 방위)-->  PlacardSeam -> BaySelect (한 표) -> MissionFSM/BayPick -> 접안점
perception/search_detector.py   --/tp/buoy (부표 색 · 선회 방향)-->  BuoySeam -> SearchSelect (한 표) -> MissionFSM/TurnPick -> LoiterGuide
perception/obstacle_avoider.py  --/vfh/command · /vfh/oa_flag-->  AvoidSeam  (장애물 구간 — 라이다 격자 경로계획)
```

**발표자료** `TP_발표.pptx` · **녹화영상** `video/TP_run_5x.mp4` (5 배속) · `video/TP_run_full.mp4` (실시간) · **소스코드** Simulink `TP_1_vrx.slx` (+ `build_tp_models.m` · `setup.m`) · ROS 2 `perception/*.py`

| 바로가기 | |
|---|---|
| ROS 2 쪽 실행 방법 | [2-1](#2-1-ros-2-쪽--가제보--인지-노드-wsl) |
| Simulink 쪽 실행 방법 | [2-2](#2-2-simulink-쪽--모델-준비--run-matlab) |
| 파일별 기능 | [4 장](#4-파일별-기능) |

## 0. 제출물 (요구조건 8-1)

| 번호 | 제출물 | 이 저장소의 자리 | 상태 |
|---|---|---|---|
| 1 | Simulink·Stateflow 모델 일체 | `TP_1_vrx.slx` · `TP_0_offline.slx` + 생성 스크립트 `build_tp_models.m` | 있음 |
| 2 | 모델 준비 스크립트 | `setup.m` | 있음 |
| 3 | ROS 2 인지 패키지 | `perception/` (파이썬 원본 + `README.md`) | 있음 |
| 4 | 실행 스크립트 | `run_all.sh` | 있음 |
| 5 | 종료 스크립트 | `stop.sh` | 있음 |
| 6 | `README.md` | 이 파일 | 있음 |
| 7 | Simulink 화면 캡처 | `img/` — 최상위 `TP_1_vrx.png` · 유도 `__Guidance` · 제어 `__OuterLoop` · `__InnerLoop` · 추력배분 `__Thrusters` · Stateflow 차트 `__MissionFSM` 외. 다시 뽑기 `TP_export_img` | 있음 |
| 8 | GCS | `TP_gcs_tp.m` (Run 하면 뜸) · 마지막 화면 `results/gcs_final.png` · 녹화는 9 번 영상 오른쪽 | 있음 |
| 9 | 연속 완주 녹화 | `video/TP_run_5x.mp4` (5 배속 · 1 분 41 초, 화면에 5배속 표시) · `video/TP_run_full.mp4` (실시간 원본) — 왼쪽 가제보 · 오른쪽 GCS, 출발선부터 종료 게이트까지 끊지 않은 한 번 (실시간 8 분 25 초, 2026-12-16 · 완주 417.4 s · 접촉 0) | 있음 |
| 10 | 실시간 플롯 녹화 | 같은 영상 — GCS 오른쪽 그래프 넷 (D4~D7 지령 대비 실제) 이 주행과 함께 움직임 | 있음 |
| 11 | 반복 시행 집계표 (5 회) | `results/TP_trials.md` · 시행별 원자료 `results/trials/t1`~`t5` | 있음 |
| 12 | 보고서 · 발표 | `REPORT.md` (설계 · 결과 · **실패 분석** · **재현 절차**) · 발표자료 `TP_발표.pptx` (10 장 — 채점 항목 A ~ E 순서, 끝 장 자체 채점표) | 있음 |

## 1. 설치 — 필요한 것

| 것 | 확인 |
|---|---|
| WSL Ubuntu 22.04 · ROS 2 Humble · VRX (`~/vrx_ws`) | `source ~/vrx_ws/install/setup.bash` 가 오류 없이 됨 |
| 강의 저장소 (제공 월드 `haeyangnuri` · 배 생성기) | `~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang/run_haeyang.sh` 가 있음 |
| MATLAB R2026a · Simulink · Stateflow · ROS Toolbox | ROS 네트워크 프로필의 **Domain ID = 7** |
| 파이썬 패키지 | ROS 가 깐 `numpy` · `rclpy` · `sensor_msgs_py` · `cv2` (따로 깔 것 없음) |

- 강의 저장소를 다른 자리에 받았으면 `TP_COURSE_DIR` 로 그 `60-텀프로젝트` 폴더를 줌
- 배(URDF)는 제공 `run_haeyang.sh` 가 처음 한 번 만듦 (1 분쯤 더 걸림)

## 2. 실행

| 환경변수 | 기본값 | 뜻 |
|---|---|---|
| `ROS_DOMAIN_ID` | **7** | MATLAB ROS 네트워크 프로필의 Domain ID 와 같아야 함 |
| `GZ_PARTITION` | **hy1** | 가제보 칸. 같은 PC 에 가제보를 하나 더 띄울 때는 다른 값 |
| `TP_COURSE_DIR` | `~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트` | 제공 월드가 있는 곳 |
| `HEADLESS` | (없음) | 1 이면 가제보 창 없이 — 자리를 비우고 돌릴 때. 화면이 잠에서 깨면 WSLg 가 창을 닫아 가제보가 통째로 꺼짐 |
| `TP_CAM_SAVE` | (없음) | 1 이면 게이트 인지 그림을 `results/cam/` 에 2 초마다 |

### 2-1. ROS 2 쪽 — 가제보 · 인지 노드 (WSL)

**① 월드 · 배 · 인지 노드 넷**

```bash
bash run_all.sh
```

- 가제보가 출발선 (북 −32, 동 0, 북향) 에 배를 띄움 → 인지 노드 넷 → 접촉 기록. 1~2 분 뒤 `다 떴다` 가 찍힘
- 손으로 따로 띄울 때 (같은 일)

```bash
# 터미널 1 — 가제보 · 배
cd ~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트/TP_haeyang && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 && bash run_haeyang.sh lite gui
```

```bash
# 터미널 2 — 인지 노드 넷 (넷 다 떠야 함 — 하나라도 빠지면 그 구간을 LOS 로만 감)
cd <이 저장소> && export ROS_DOMAIN_ID=7 GZ_PARTITION=hy1 PYTHONNOUSERSITE=1 && source /opt/ros/humble/setup.bash && { python3 perception/obstacle_avoider.py & python3 perception/gate_detector.py & python3 perception/placard_detector.py --ros-args -p target:=green_circle & python3 perception/search_detector.py; }
```

- 확인 — `ros2 node list | grep tp_` 에 `tp_obstacle_avoider` · `tp_gate_detector` · `tp_placard_detector` · `tp_search_detector` 넷
- 배는 출발대에 **묶인 채로** 둠

**② 배 풀기 — Simulink Run 바로 전에 한 줄**

```bash
bash release.sh
```

- `/vrx/release` 로 배를 풀고 곧바로 출발선 (동 0 · 북 −32 · 북향) 에 다시 놓음 (`set_pose`, 강의 `goto.sh` 와 같은 서비스)
  - 묶여 있어도 출발대째 2~3 m 밀려 있어, 그대로 출발하면 1 번 게이트로 비스듬히 들어감
  - 풀고 Run 을 누르기까지 1~2 m 밀려도 됨 — 유도가 출발선 → 1 번 게이트 직선에 붙어 감 (REPORT.md 5 장 10 번)

### 2-2. Simulink 쪽 — 모델 준비 · Run (MATLAB)


```matlab
cd <이 저장소>          % 예) \\wsl.localhost\Ubuntu-22.04\home\<계정>\<저장소>
setup                   % 경로 · 파라미터 · 모델 로드 · 미리 컴파일 · ROS 도메인
open_system('TP_1_vrx') % 그리고 Run
```

- Finish 에 들면 스스로 멈춤 (약 8 분). 멈추면 추력 0 을 보내고 판정 · 보고서 · 그림을 남김
- `TP_vrx_run` 을 치면 같은 일을 함 — 실행 직전에 RTF 를 재어 페이싱을 맞춤
- `setup` 은 MATLAB 을 켤 때마다 한 번 (안 쳐도 Run 이 InitFcn 에서 부르지만, 그러면 준비 1 분이 Run 뒤에 지나감)
- 한 줄로 — `bash run_all.sh --matlab` (띄움 → 배 풀기 → TP_vrx_run → stop.sh)
- 반복 시행 — `bash run_all.sh && bash release.sh && bash tools/run_trials.sh 5` → MATLAB `TP_trials` → `results/TP_trials.md`

### 2-3. 끝낼 때 (반드시, WSL)

```bash
bash stop.sh
```

- `run_all.sh` 가 띄운 것만 끔 (`gz sim` 포함). 접촉 건수를 보임
- 강의 자료의 `stop_vrx.sh` 는 프로세스 이름으로 끄므로 남의 가제보까지 끔 — 쓰지 않음

### 2-4. 가제보 없이 — 오프라인 쌍둥이

```matlab
setup
TP_offline_run          % 또는 open_system('TP_0_offline') 후 Run
```

## 3. 결과 확인

| 파일 | 내용 |
|---|---|
| `results/TP_vrx_report.md` · `TP_offline_report.md` | 구간별 판정 (A1~A6 · B1~B4 · D4~D7 수치) · 상태 전이 기록 |
| `results/TP_*_map.png` | 항적 지도 — 구간마다 색, 장애물 · 경계선 |
| `results/TP_*_ts.png` | 지령 대비 실제 — 선수각 · u · v · 위치 |
| `results/contacts.txt` | 가제보 `/vrx/contacts` 원본 |
| `results/logs/` | 가제보 · 인지 노드 로그 |

- 주행 중 실시간 화면 두 가지 — 둘 다 **지령 대비 실제** (D4~D7)
  - **GCS 창** (`TP_gcs_tp.m`) — Run 을 누르면 모델 InitFcn 이 띄움. 왼쪽 위성지도 · 아래 현재 모드 · 오른쪽 그래프 넷. 끝나면 `results/gcs_final.png`
  - 모델의 `LivePlots` Scope — 같은 네 쌍을 칸을 나눠
- GCS 를 끄려면 `setup.m` 의 `gcs_on = 0` (모델 · 결과는 같음)

## 4. 파일별 기능

| 파일 | 역할 |
|---|---|
| `setup.m` | **모델 준비** — 경로 · 코스 · 웨이포인트 23 · 구간표 15 · 유지점표 · 선회표 · 게인 · 장애물 기하 · 모델 · ROS · 실행 설정 |
| `build_tp_models.m` | `TP_0_offline.slx` · `TP_1_vrx.slx` 생성 (`setup` 이 필요할 때 부름) |
| `TP_offline_run.m` · `TP_vrx_run.m` | sim → 판정 → 보고서 · 그림 |
| `TP_export_img.m` · `img/` | 제출용 Simulink 화면 캡처 (8-1 의 7 번) — `setup; TP_export_img` 로 다시 뽑음 |
| `TP_gcs_tp.m` | **GCS** — 위성지도 (Esri 타일, 인터넷 필요 · 못 받으면 지형도로) 위 항적 · 선수방향 · 현재 모드, 그래프 넷. 강의 `TP_manual/TP_gcs.m` 을 고친 것 — 조종 버튼을 빼고 모드 · 지령을 더함 |
| `TP_after_run.m` · `TP_stop_thrusters.m` | Run 으로 돌렸을 때 모델 StopFcn 이 부름 |
| `TP_judge.m` · `TP_report.m` · `TP_plot.m` · `TP_course.m` | 판정 (선체 사각형 접촉 포함) · 보고서 · 그림 · 장애물 기하 |
| `run_all.sh` · `release.sh` · `stop.sh` | 월드 · 배 · 인지 노드 띄우기 / 배 풀기 (출발선에 놓음) / 끄기 |
| `tools/run_trials.sh` · `TP_trials.m` | 반복 시행 N 회 → `results/trials/t*` · 집계표 `results/TP_trials.md` |
| `REPORT.md` · `TP_발표.pptx` | 보고서 (실패 분석 · 재현 절차) · 발표자료 (첫 장 GitHub 주소 · 끝 장 자체 채점표) |
| `video/TP_run_5x.mp4` · `video/TP_run_full.mp4` | 연속 완주 녹화 (가제보 + GCS · 실시간 플롯) — 5 배속 (발표용, PPT 에 들어 있음) · 실시간 원본 |
| `tools/make_ppt.ps1` | 발표자료를 설치된 PowerPoint 로 다시 만드는 스크립트 (Windows PowerShell) |
| `perception/` | ROS 2 인지 노드 (파이썬 원본) — `gate_detector.py` (카메라 게이트) · `placard_detector.py` (카메라 도킹 표식) · `search_detector.py` (카메라 탐색 부표 색) · `obstacle_avoider.py` (라이다 회피). `perception/README.md` |
| `tools/*.m` | 블록 그리기 도우미 20 개 — 강의 `_tools` 에서 `build_tp_models.m` 이 실제로 부르는 것만 가져옴 (이 저장소만 받아도 모델이 만들어지게) |

## 5. 임무 사슬 (Stateflow 한 장 — Mission 영역 15 상태 + BayPick · TurnPick 영역)

| # | 상태 | 모드 | 끝나는 조건 |
|---|---|---|---|
| 1 | Gates | 카메라 + LOS | 게이트 6 통과 후 WP1 접근점 도달 |
| 2 | WP1_Hold | 위치유지 (GPS · IMU) | 링 5 m 안 · 0.1 m/s 이하 7 s |
| 3 | ToDock | LOS | 도크 접근점 |
| 4 | Dock | 접안 | 표식으로 고른 베이에 — 접근 → 자세 → 옆걸음 → 정지 3 s |
| 5 | DockOut | 위치유지 | 접근점으로 옆걸음 복귀 |
| 6 | TurnWest | 위치유지 | 제자리에서 서향 (8° 안) |
| 7 | ToRed | LOS | 빨강 선회 진입점 |
| 8~10 | Search_Red/Green/Yellow | 선회 (방향은 카메라 색) | 1.05 바퀴 · 방향 일치 · 다음 목표 쪽 35° 안 |
| 11 | ToWP2 | LOS | WP2 유지점 |
| 12 | WP2_Hold | 위치유지 | 링 5 m 안 · 0.1 m/s 이하 7 s |
| 13 | Obstacle | 라이다 격자 경로 | 진입 게이트 → 종료 게이트 (사이 길은 계획기가 만듦) |
| 14 | ExitGate | 카메라 + LOS | 종료 게이트 통과 |
| 15 | Finish | 위치유지 | 끝 — 10 s 뒤 자동 정지 |

## 5-1. 항로추종 — 카메라로 게이트 중심 방위를 따라감 (요구조건 3-1)

| 단계 | 어디서 | 하는 일 |
|---|---|---|
| 색 덩어리 | `gate_detector.py` | HSV 문턱값 (강의 `tp_percep.py` 의 값) → 빨강 · 초록 덩어리 |
| 쌍 묶기 | `gate_detector.py` | 빨강이 오른쪽 · 아래 끝 높이 비슷 · 면적비 4 이하 → 면적 합이 가장 큰 쌍 (가장 가까운 게이트) |
| 중심 방위 | `gate_detector.py` | 두 부표 방위의 평균 → `/tp/gate` (선수 기준, 우현 +) |
| 받기 | Simulink `GateSeam` | 0.5 s 안에 온 값만 `cam_ok` |
| 고르기 | Simulink `Mission/ModeSwitch` | Gates · ExitGate 구간에서 `psi_ref = psi + 방위`. 지도 LOS 와 35° 넘게 다르거나 쌍이 안 보이면 LOS |
| 돌리기 | Simulink `InnerLoop` | 선수각 P–D + 요레이트 피드포워드 → 추력배분 (W08 그대로) |

- 오프라인 쌍둥이는 `FakeCam` 이 지도 위 부표를 카메라 자리 (앞 1.0 m · 반화각 40° · 2.5~25 m) 에서 같은 규칙으로 봄
- 게이트에 바짝 붙으면 두 부표가 화면 양옆으로 나감 — 그 몇 초는 LOS 가 이어받음. 보고서 A1 줄에 카메라로 조향한 시간 비율이 찍힘

## 5-2. 위치유지 — GPS · IMU 항법 + 3 자유도 정지 유지 (요구조건 3-2)

**항법** (`NavGpsImu` — 오프라인 · VRX 같은 블록, 전 구간이 씀)

| 무엇 | 어디서 | 식 |
|---|---|---|
| 위치 | GPS `/wamv/sensors/gps/gps/fix` (19 Hz) | 북 = (위도 − 35.1862095) / 9.0136e-6, 동 = (경도 − 128.5665903) / 1.0979e-5 (요구조건 7-6) |
| 안테나 보정 | 〃 | 안테나가 선체 뒤 0.85 m → 북 += 0.85 cos ψ, 동 += 0.85 sin ψ |
| 선수각 ψ | IMU `/wamv/sensors/imu/imu/data` (95 Hz) | ψ = 90° − ENU yaw (IMU 자세는 ENU 기준) |
| 요레이트 r | 〃 | r = −자이로 z, 1 차 저역 0.1 s (자이로 잡음 0.009 rad/s) |
| 속도 u · v | GPS 미분 | 선체 중심 위치를 GPS 시각 간격으로 미분 → 1 차 저역 0.3 s → 선체 축으로 돌림 |

- 가제보 참값 오도메트리는 **판정과 항법 오차를 재는 데만** 씀 (태그 `x_t …`). 보고서에 항법 오차 줄이 찍힘
- 2026-12-12 실측 — 묶어 둔 배에서 안테나 보정 위치가 참값과 2~7 cm, IMU yaw 는 참값과 0.1° 안. 자이로 부호는 오도메트리와 같음
- 오프라인은 `FakeGpsImu` 가 참값으로 같은 꼴의 위경도 · 쿼터니언 · 자이로(바이어스 0.005 rad/s)를 만들어 같은 항법 블록에 넣음

**정지 유지 제어** (6 주차 선수추진기 모델 그대로)

| 단계 | 블록 | 내용 |
|---|---|---|
| 유지점 | `HoldGuide` | WP1 — 부표 서쪽 4 m, 북향 · WP2 — 부표 북쪽 4.5 m, 서향 (제자리에서 돌 때 선체 반경 2.74 m) |
| 위치 → 속도 | `OuterLoop` | 북·동 오차를 선체 축으로 돌려 P (0.4) → u · v 지령 (1.5 · 0.6 m/s 에서 자름) |
| 속도 → 힘 | `InnerLoop` | 전진 PI · 횡 PI (300 · 100), 선수각 P–D |
| 힘 → 추진기 | `InnerLoop/Alloc` | 좌 · 우 · **선수추진기** |
| 판정 | `HoldGuide` | 부표 5 m 안 · 대지속력 0.1 m/s 이하가 7 s (규정 5 s 에 2 s 여유) → 다음 구간 |

## 5-3. 도킹 — 표식으로 베이를 고르고 순수 옆걸음으로 들어감 (요구조건 3-3)

- 경기 때 받는 것은 **표식 이름 하나** — `setup.m` 의 `dock_target` (`red_triangle` · `green_circle` · `blue_square`)
- 베이 자리는 모델이 **카메라로 찾음**. 월드의 정답(`bay_true_k`)은 판정과 오프라인 가짜 카메라만 봄

**베이 선택** (요구조건 "학생이 만들 것 — 베이 선택 판단 (Stateflow)")

| 단계 | 어디서 | 내용 |
|---|---|---|
| 표식 찾기 | `placard_detector.py` | 다섯 색 HSV (강의 `tp_percep.py` 값) → 수평선 **위** 덩어리만 (판 높이 3.0 m > 카메라 1.6 m · 부표는 늘 아래) |
| 모양 | 〃 | 덩어리 넓이 ÷ 최소 외접 원 · 사각형 · 삼각형 넓이 → 가장 큰 것. 제공 판정(꼭짓점 · 채움률)은 12 m 밖 삼각형을 원으로 읽었음 |
| 지정 표식 방위 | 〃 | 색과 모양이 둘 다 맞는 것 → `/tp/placard` x (선수 기준, 우현 +) |
| 방위 → 베이 | `BaySelect/PlcRay` | 방위선을 표식 줄(북 29.38)까지 그어 동쪽 자리 → 가장 가까운 베이 (3 m 안일 때만 한 표) |
| 확정 | `Mission/MissionFSM` 의 **BayPick** 영역 (Stateflow) | Wait → **Look** (WP1 유지부터 — 북향이라 세 베이가 다 화각 안) → 같은 베이 6 번 연속이면 **Locked**, 도킹 구간에 들도록 못 정하면 **Fallback** (가운데) |
| 넘김 | `Guidance/BaySub` | 고른 베이 동쪽 값을 접안점(`dock_q` 2 번) · 빠져나온 자리(`hold_tab` 2 · 3 행)에 끼움 |

- 가제보 실측 (2026-12-12, 배를 세 자리에 놓고) — 세 표식 모두 색 · 모양 맞음, 오인 0
  - 모양 채움률 — 원 0.89~0.94 · 네모 0.91~1.00 · 세모 0.86~0.92 (제 모양). 다른 모양 쪽은 0.43~0.82
  - 전 구간 주행 (지정 빨강 세모) — WP1 유지 중 37.4 s 에 카메라로 동 베이 확정 → 끝 (북 26.21, 동 8.60), B3 자세오차 최대 0.87° · |u| 0.062 m/s
  - 도크 밖에서는 부표를 표식으로 잘못 읽는 일이 있음 → Look 은 WP1 유지 · ToDock 동안만, 방위선이 베이 3 m 안일 때만 표
  - WP1 유지점(북 10 · 동 −4, 북향)에서 방위 — 파랑 −14.1° · 초록 +12.4° · 빨강 +34.7° (기하로 낸 값 −14.0 · +12.2 · +34.4°)

**접근 경로 · 옆걸음** (W06 · W08 접안 3 단계 `BerthGuide`)

| 단계 | 기준점 | 선수각 | 넘어가는 조건 |
|---|---|---|---|
| 0 접근 | 접근점 = 베이 가운데의 남쪽 10 m (북 16.15) | 접근점을 봄 | 접근점 1.5 m 안 |
| 1 자세 | 접근점에 묶음 | 90° (선수 동쪽) | 자세오차 < 3° · 전진속력 < 0.08 m/s |
| 2 **순수 옆걸음** | 베이 안 접안점 (북 26.15) | 90° 그대로 | 접안점 1 m 안 — 배는 좌현(북)으로 옆걸음 |
| 3 정지 | 접안점 | 90° | 대지속력 ≤ 0.1 m/s 가 3 s → 다음 구간 |

- 옆걸음 추력 배분 (`InnerLoop/Alloc`) — 횡력 Y 는 선수추진기, 그때 생기는 요 모멘트 l3·FB 를 좌 · 우 추진기가 되받음
  - FB = Y,  FL = X/2 + (N − l3·FB)/2b,  FR = X/2 − (N − l3·FB)/2b
- 선수 진입이 아니라 **배를 가로로** 넣으므로 좌우 여유는 1.55 m (선체 길이 4.9 m, 베이 폭 8.0 m)
- 빠져나올 때도 옆걸음 (`DockOut`), 그다음 제자리에서 서쪽으로 돌림 (`TurnWest`)

## 5-4. 탐색 — 부표 색으로 방향을 정하고 원 궤도를 돎 (요구조건 3-4)

- 부표 자리(빨강 북 28 · 동 −31, 초록 23 · −57, 노랑 7 · −42)는 지도값. **선회 방향은 카메라가 본 색**으로 정함
- 규정 5.2(6) — 빨강 · 초록 우현선회(시계), 노랑 좌현선회(반시계)

**색 → 방향** (제공 `see_search.py`: "Stateflow 가 좌/우 한 비트를 받아서")

| 단계 | 어디서 | 내용 |
|---|---|---|
| 색 | `search_detector.py` | 빨강 · 초록 · 노랑 HSV (`tp_percep.py` 값) → **가장 큰 덩어리** 하나 (`see_search.py` 규칙). 아래 끝이 수평선 아래인 것만 (도크 표식 제외) |
| 방향 한 비트 | 〃 | 규정 표 `TURN` (`see_search.py` 그대로) → `/tp/buoy` z = +1 우현 · −1 좌현 |
| 이 부표인가 | `SearchSelect/BuoyGate` | 지도상 이 구간 부표 방위와 8° 안 · 거리 6~35 m 일 때만 한 표 — 다른 부표(게이트 · 다음 부표)를 섞지 않게 |
| 확정 | `Mission/MissionFSM` 의 **TurnPick** 영역 (Stateflow) | Idle → **Look** (선회 구간마다 새로) → 같은 방향 6 번 연속이면 **Locked**, 원 반경 1.5 배 안까지 못 정하면 **Fallback** (`loiter_tab` 부호) |

**궤적 생성 · 추종** (`Guidance/LoiterGuide`, W07 벡터필드)

| 항목 | 값 |
|---|---|
| 확정 전 | 부표 중심 쪽으로 곧장 — 방향을 모른 채 원에 붙지 않게 |
| 확정 뒤 | χ = θ + atan2(p_c·r, −(r − r_d)), p_c = 0.5 × 방향 비트, r_d = 5.0 m |
| 요레이트 피드포워드 | r = 방향 × U / r_d (U 1.2 m/s) → InnerLoop |
| 바퀴 세기 | 원 ±30 % 안에 든 뒤부터 θ 누적. 방향 부호가 같은 것만 인정 |
| 빠지는 자리 | 1.05 바퀴 뒤, 다음 목표 쪽 ±35° 자리에서 (다음 길이 이 부표를 가로지르지 않게) |

- 가제보 전 구간 (2026-12-15) — 방향 세 번 모두 카메라 색으로 확정 (빨강 0.4 · 초록 3.0 · 노랑 5.4 s), 누적 +454 · +405 · −515°, 최근접 5.9 · 5.8 · 5.5 m
- 오프라인 시험 (2026-12-15) — 방향 세 번 모두 카메라 색으로 확정 (빨강 1.0 · 초록 2.6 · 노랑 5.2 s). `loiter_tab` 부호를 **일부러 뒤집어도** 같은 방향으로 돎

## 5-5. 장애물회피 — 라이다로 지도를 쌓고 경로를 그때그때 만듦 (요구조건 3-5)

- Simulink 가 주는 목표는 **진입 게이트 → 종료 게이트** 둘뿐. 차단벽 넷을 북 → 남 → 북 → 남 으로 꺾는 길은 계획기가 만듦
- 전에는(2026-12-12) 지도를 보고 손으로 놓은 웨이포인트 열한 개를 LOS 로 따라감 — 회피기가 한 번도 켜지지 않았음 (0.0 s)

**경로 생성** (`perception/avoid_core.py` `GridPlanner`, `obstacle_avoider.py` 가 10 Hz 로 부름)

| 단계 | 내용 |
|---|---|
| 1 점 | 3D 라이다 점군 → 롤 · 피치 보정 → 월드 높이 0.35~2.5 m → 0.3 m 칸에 기억 (장애물 구간 점은 지우지 않음) |
| 2 경계 | 가상경계선 (동 −70~−30, 북 −46~−8) 을 벽으로 넣음. 진입구 · 종료구만 뚫음 — 이탈은 실격이고 로프는 라이다에 안 보임 |
| 3 격자 | 0.4 m 격자. 못 본 곳은 비었다고 봄 → 벽을 보는 순간 경로가 그 끝을 돌아가게 바뀜 |
| 4 비용 | 가장 가까운 점까지 거리 d — d < 1.9 m 는 막음 (선체 반폭 1.23 + 여유), 4.0 m 까지 (4 − d)² 벌점 → 통로 가운데 |
| 5 경로 | 종료 게이트에서 거꾸로 Dijkstra (8 방향) → 배 자리에서 비용이 줄어드는 쪽으로 따라감 |
| 6 지령 | 경로 4 m 앞 점의 방위 → `/vfh/command`. 방위 오차 25° 넘으면 0.4 배 속력 (작게 돎) |

- 제어는 하지 않음 — 방위와 속력까지. 따라가는 것은 Simulink (`Mission/ModeSwitch` mode 5 → RefModel → InnerLoop)
- 경계 밖 · 다른 구간에서는 예전 반응형 계획기(호 다발) 그대로
- 오프라인에는 라이다가 없어 `FakeAvoid` 가 지도 길(`obs_ref`)로 같은 꼴의 지령을 냄 — 가제보에서는 쓰지 않음

**모의 시험** (지도 기하로 만든 가짜 라이다 — 15 m · 2 m 안 못 봄 · 1° 가림, 단순 배 모델)

| 선회율 상한 | 걸린 시간 | 최소 여유 | 경계 이탈 |
|---|---|---|---|
| 15 °/s | 85 s | 1.91 m | 0 |
| 8 °/s | 98 s | 1.92 m | 0 |
| 6 °/s | 114 s | 1.81 m | 0 |
| 5 °/s + 점 잡음 0.2 m | 139 s | 1.50 m | 0 |

- 처음 값 (속력 0.6 배 · 35°) 은 6 °/s 에서 −0.31 m — 벽 끝을 쓸음. 돌 때 더 늦추게 바꿈
- 가제보 전 구간 (2026-12-15) — 장애물 구간 88.0 s (손 웨이포인트 때 92.8 s), 계획기 켜짐 76.6 s, 구간 선체 최소 여유 1.31 m, 경계 최소 여유 6.55 m, 종료 북 −39.44, 접촉 0

## 6. 주차 모델(W08)에서 바꾼 것

| 항목 | W08 | 여기 | 까닭 |
|---|---|---|---|
| 선수각 게인 | Kp 400 · Kd 200 | Kp 1200 · Kd 600 | 반경 5 m 선회 정상오차 18° (Nr·r / Kp) |
| 요레이트 D 항 | −Kd·r | Kd·(r_ref − r) + Nr·r_ref | 선회 중 Nr·r 를 미리 줌 |
| 선수각 지령 | 유도 출력 그대로 | **기준 모델** (2 차, ωn 3 · ζ 1 · 20°/s) → ψ_d · r_d | 게이트 S 자 · 웨이포인트 · 카메라 전환에서 지령이 튀어 D4 7.2°. LOS · 선회 · 회피 모드에서만 (위치유지는 그대로) |
| 게이트 카메라 | — | LOS 선수각 + 0.5 × (카메라 − LOS), 시상수 1 s | 통째로 바꿔 타면 쌍이 깜박일 때 지령이 ±20° 튀어 선미가 부표 0.04 m 까지 |
| LOS 첫 다리 | 들어선 자리 → 첫 점 | 첫 점이 4 m 안이면 건너뜀 | 출발선에서 1.8 m 밀린 채 시작하자 옆의 출발점을 찾아 +110° 돌다 1 번 게이트 접촉 |
| 선회 p_c | 0.15 | 0.5 | 0.15 는 네모꼴로 출렁여 부표 2.8 m 까지 |
| 유지점 | 부표 위 | 부표에서 4 m 이상 | 제자리 회전 시 선체 반경 2.74 m |
| 도크 이탈 | — | 옆걸음 복귀 → 제자리 서향 | 동향 그대로 LOS 로 돌면 WP1 부표 접촉 |
| 회피기 | 9 주차 실행 파일 · 2D scan | 자체 파이썬 · 3D 점군 + 기억 | 장애물 윗면이 scan 한 줄 아래 · 2 m 안 사각 |

## 7. 결과

| 시행 | 날짜 | 완주 | 접촉 | A / B | D4 · D5 · D6 · D7 |
|---|---|---|---|---|---|
| 오프라인 | 2026-12-11 | 447.3 s | 0 | 40 / 20 | 5.89° · 0.044 · 0.127 · 0.30 |
| VRX (9 주차 회피기) | 2026-12-11 | 463.6 s | 0 | 40 / 19 | 6.28° · 0.107 · 0.143 · 0.31 |
| VRX (카메라 게이트 · 자체 회피기 · 참값 항법) | 2026-12-12 | 451.6 s | 0 | 40 / 19 | 6.56° · — · — · — |
| VRX (카메라 게이트 · 자체 회피기 · **GPS·IMU 항법**) | 2026-12-12 | 456.9 s | 0 | 40 / 19 | 6.90° · — · — · 0.22/0.27 (WP1/WP2) |
| VRX (+ 출발선 재배치 · 탐색 1.2 m/s) | 2026-12-12 | **422.2 s** | 0 | **40 / 20** | 7.20° · — · — · 0.23/0.27 (WP1/WP2) |
| VRX (+ 선수각 기준 모델) | 2026-12-12 | **423.3 s** | 0 | **40 / 20** | **2.65°** · 0.051 · 0.134 · 0.29 |
| VRX (+ 표식 인지 베이 선택, 지정 **빨강 세모** → 동 베이) | 2026-12-12 | **436.4 s** | 0 | **40 / 20** | 2.51° · — · — · — |
| VRX (+ 탐색 방향을 카메라 색으로) | 2026-12-15 | **401.0 s** | 0 | **40 / 20** | 2.92° · — · — · — |
| VRX (+ 장애물 라이다 격자 경로계획) | 2026-12-15 | **395.9 s** | 0 | **40 / 20** | 2.64° · — · — · — |
| VRX (+ Stateflow 차트 하나로 합침 · GCS 켬) | 2026-12-15 | **410.1 s** | 0 | **40 / 20** | 2.64° · 0.051 · 0.135 · 0.30 |

- GPS·IMU 항법 오차 (참값 대비, VRX) — 위치 RMS 0.04 m (최대 0.13) · 선수각 0.54° · 속도 0.060 m/s
- 고치기 전 첫 시행은 위치 RMS 0.33 m · 최대 0.78 m 로 **0.4 s 늦었고** WP2 부표에 닿음. 원인은 ROS 구독 큐 깊이 10 — 1 로 바꿈

- D4 — 기준 모델을 넣기 전에는 5° 를 넘었음 (게이트 S 자 12.5° · 탐색 6~7°). 넣은 뒤 VRX 2.65° (날 지령 대비로도 5.26°)
- 자체 회피기(`perception/`)로 바꾼 뒤의 VRX 시행은 아래 칸에 더함

| 판 | 날짜 | 시행 | 완주 | 접촉 | A / B | D4 · D5 · D6 · D7 |
|---|---|---|---|---|---|---|
| + 출발 첫 다리 · 게이트 카메라 보정 (최종) | 2026-12-16 | **5 회** | **5/5 · 422.5 ± 1.3 s** | **0** | **40 / 20 (5 회 모두)** | 2.35~2.45° · 0.049 · 0.131~0.137 · 0.28~0.30 |

- 5 회 집계표 — `results/TP_trials.md`. 안 됐던 시행과 고친 것 — `REPORT.md` 5 장

## 8. 자주 걸리는 곳

| 증상 | 할 일 |
|---|---|
| `run_all.sh` 가 "창을 띄울 수 없는 상태" 로 멈춤 | 창이 실제로 뜨는데 점검만 걸리면 `SKIP_GUI_CHECK=1 bash run_all.sh`. 아니면 PowerShell `wsl --shutdown` |
| MATLAB 에서 토픽이 안 보임 | ROS 네트워크 프로필 Domain ID 와 `ROS_DOMAIN_ID` 가 다름 |
| 배가 두 척 · 값이 튐 | 다른 가제보와 `GZ_PARTITION` 이 같음 — 다른 값으로 |
| 인지 노드가 `_ARRAY_API not found` | `~/.local` 의 NumPy 2 — `run_all.sh` 는 `PYTHONNOUSERSITE=1` 로 띄움 |
| `이미 떠 있는 것 같음` | 앞 실행을 `bash stop.sh` 로 끄지 않았음 |
