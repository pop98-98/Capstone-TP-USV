%% setup — 텀프로젝트 종합임무 모델 준비 (경로 · 파라미터 · 모델 · 실행 설정을 한 번에)
%
%   >> setup            한 번 돌려 두면 run 파일은 sim · 판정만 한다
%
%   하는 일
%     0      경로 — 이 폴더를 addpath
%     1~12   변수 대입 — 코스 · 웨이포인트 · 구간표 · 유지점표 · 선회표 · 게인 · 배 · 시간
%     13     장애물 기하 C (TP_course) — 판정 · 그림이 매번 다시 계산하지 않게
%     14     모델 — 없거나 build_tp_models.m 이 더 새로우면 다시 만들고, 둘 다 메모리에 올림 · 미리 컴파일
%     15     ROS 도메인 — ROS 네트워크 프로필 값으로 ROS_DOMAIN_ID (Simulink 블록과 ros2 함수를 맞춤)
%     16     실행 설정 in_off · in_vrx (Simulink.SimulationInput) · 결과 폴더
%     끝     tp_ready = true — TP_offline_run · TP_vrx_run 은 이것이 있으면 setup 을 건너뜀
%
%   값을 고쳤으면 setup 을 **다시 돌릴 것** (run 파일은 이미 깔린 값을 그대로 씀)
%
%   좌표는 전부 **월드 NED** 다 — x 북(north), y 동(east) [m]. 원점은 월드 원점
%   (35.1862095 N · 128.5665903 E). 가제보 ENU 와는 x·y 가 바뀐다:
%       NED 북 = ENU y,   NED 동 = ENU x
%   그래서 Nav 의 origin_north · origin_east 를 0 으로 두어 월드 좌표를 그대로 쓴다.
%
%   어디서 가져왔는가 — 새로 설계한 게인은 없다
%     선수각 P–D · 서지/스웨이 PI · 위치 P · 추력배분   W06 · W08 실습 E 와 같은 값
%     LOS (atan2 + lookahead)                          W05
%     원 궤도 벡터필드 (p_c 부호 = 방향)              W07
%     Stateflow 미션 + 모드 선택                       W08
%     접안 3단계 (접근 -> 자세 -> 순수 옆걸음)         W06 TaskRef · W08 BerthRef
%     회피 이음새 (/vfh/command · /vfh/oa_flag)       W09
%     3 추진기 (좌 · 우 · 선수)                       W06

%% 0. 경로 — 이 파일이 있는 폴더를 MATLAB 경로에 올림 (어느 폴더에서 불러도 됨. 절대경로 없음)
tp_dir = fileparts(mfilename('fullpath'));
if isempty(tp_dir), tp_dir = pwd; end
addpath(tp_dir);  addpath(fullfile(tp_dir, 'tools'));

%% 1. 코스 — 요구조건 3 장의 숫자 그대로 [북, 동]
course.start   = [-32.0,   0.0];
course.gates   = [-26.0  0.0; -20.5  2.6; -15.0  2.6; -9.5  0.0; -4.0 -2.6; 1.5 -2.6];  % 중심
course.gate_hw = 4.5;                         % 게이트 반폭 [m]
course.wp1     = [ 10.0,   0.0];
course.wp2     = [-14.0, -20.0];
course.bays_e  = [-8.6, 0.0, 8.6];            % 서 파랑 네모 · 가운데 초록 원 · 동 빨강 세모
course.bay_names = {'blue_square', 'green_circle', 'red_triangle'};
course.dock_in = 22.5;   course.dock_back = 29.8;
course.red     = [ 28.0, -31.0];
course.green   = [ 23.0, -57.0];
course.yellow  = [  7.0, -42.0];
course.obs_box = [-46 -8; -70 -30];           % 북 범위; 동 범위 — 가상경계선
course.exit_gate = [-39.0, -70.0];            % 종료 게이트 중심 (빨강 북 -34 · 초록 북 -44)

%% 2. 이번 시행의 지정값 — 경기 때 받는 것은 **표식 이름 하나** (색_모양)
%    어느 베이인지는 모델이 **카메라로 찾음** — placard_detector.py (방위) -> Stateflow BaySelect (베이 확정)
%    run_all.sh 가 이 줄을 읽어 placard_detector 에 target 으로 넘김 (값이 한 곳에만 있게). 한 줄 꼴을 지킬 것
dock_target = 'green_circle';                 % red_triangle · green_circle · blue_square (월드에 놓인 셋)
course.plc_n = 29.38;                         % 표식 판 북 (뒷벽 남쪽 면 앞) — 판 가운데 높이 3.0 m
%    베이 선택 [표식 북, 카메라 앞 거리, 맞춤 허용 m, 연속 일치 수, 대체 베이]
%      방위선을 표식 줄(북 29.38)까지 그어 동쪽 위치를 구하고 가장 가까운 베이 — 허용 안이면 한 표
%      같은 베이가 연속 n 번 나오면 확정. 도킹 구간에 들도록 못 정하면 대체 베이(가운데)로 감
bay_prm = [course.plc_n, 1.0, 3.0, 6, 2];
%    아래 둘은 **판정 · 오프라인 가짜 카메라만** 씀 (월드의 정답). 제어 모델은 보지 않음
bay_true_k = find(strcmp(course.bay_names, dock_target));
assert(~isempty(bay_true_k), 'dock_target 이 표식 이름이 아님: %s', dock_target);
plc_true = [course.plc_n, course.bays_e(bay_true_k)];
bay_e  = 0;                                   % 자리 채움 — 실행 중 BaySelect 가 고른 베이로 바뀜 (dock_q · hold_tab 2 · 3 행)

%% 3. 웨이포인트 — 구간마다 쓰는 범위는 구간표(task_tab)의 i0..i1
%    각 LOS 구간은 **그 구간에 들어선 자리**에서 i0 번 점으로 첫 다리를 긋는다
%    1 번은 출발선 — 첫 다리가 "구간에 들어선 자리 -> 1 번" 이라, 출발선에 있으면 곧바로 지나쳐
%    둘째 다리 (출발선 -> 1 번 게이트) 가 북향 직선이 됨. 출발대째 밀린 배가 1 번 게이트로
%    비스듬히 들어가 초록 부표에 0.27 m 까지 붙던 것 (2026-12-12 VRX) 을 막음
wp = [ course.start;                %  1     출발선 (북 -32 · 동 0)
       course.gates;                %  2- 7  게이트 여섯 중심 — 순서대로
        7.0  -4.0;                  %  8     WP1 유지점 남쪽 3 m — 북향으로 들어와 멈춤
       13.0  -6.0;                  %  9     도킹으로 — WP1 부표를 4 m 밖으로 비켜 감
       16.0 -18.0;                  % 10     도크 서남 모서리 밖 — 빨강으로 가는 길
       -9.5 -20.5;                  % 11     WP2 유지점 (노랑에서 곧장)
      -15.0 -30.0;                  % 12     장애물 진입 게이트 중심 (빨강 북 -10 · 초록 북 -20)
      -39.0 -70.0;                  % 13     종료 게이트 중심 — 그 사이 길은 라이다 격자 계획기가 만듦
      -39.0 -78.0 ];                % 14     종료 게이트를 지나 멈출 자리
%    장애물 구간 사이 길 — **오프라인 전용** (오프라인에는 라이다가 없어 FakeAvoid 가 이 길로 회피 지령을 흉내 냄)
%    가제보에서는 쓰지 않음. 예전(2026-12-12)에 손으로 놓아 LOS 로 따라가던 점들
obs_ref = [ -16.6 -35.0;  -20.0 -39.0;  -34.0 -39.0;  -37.4 -44.0;  -34.0 -49.0;  -20.0 -49.0; ...
            -16.6 -54.0;  -20.0 -59.0;  -34.0 -59.0;  -37.4 -64.0;  -39.0 -70.0 ];
wp_north = wp(:,1)';   wp_east = wp(:,2)';

%% 4. 유지점 표
%    [목표북 목표동 선수각deg  판정중심북 판정중심동  판정반경 정지속력 유지초  자세허용deg]
%    유지점은 **부표에서 4 m 이상 비킨 자리**다. 제자리에서 돌 때 선체가 휩쓰는 반경이 2.74 m,
%    부표 반지름 0.5 m 라 3 m 로는 돌다가 닿음 (오프라인 1 차 — WP2 에서 접촉)
%    자세허용 0 이면 자세를 보지 않음
L_app  = 10;                                  % 도크 접근점을 접안점 남쪽 몇 m 에
dock_n = 26.15;                               % 접안점 북 — 베이 가운데 (입구 22.5 · 뒷벽 안 29.5)
app_n  = dock_n - L_app;                      % 접근점 북 16.15
hold_tab = [ 10.0  -4.0    0    course.wp1    5.0  0.10   7.0   0;   % 1 WP1 (부표 서쪽 4 m, 북향)
             app_n bay_e  90    app_n bay_e    1.5  0.25   1.0   0;   % 2 도크에서 옆걸음으로 빠져나온 자리
             app_n bay_e -90    app_n bay_e    1.5  0.15   1.0   8;   % 3 그 자리에서 서쪽으로 돌려 세움
             -9.5 -20.5  -90    course.wp2    5.0  0.10   7.0   0;   % 4 WP2 (부표 북쪽 4.5 m, 서향)
            -39.0 -78.0  -90   -39.0 -78.0    1.0  0.10   1e9   0];  % 5 끝 — 끝나지 않음

%% 5. 선회 표 — [중심북 중심동 반경 p_c 바퀴  다음목표북 다음목표동]
%    p_c 부호가 방향 — + 시계(우현선회) · − 반시계(좌현선회). 규정 5.2(6)
%    실제 방향은 카메라가 본 부표 색으로 Stateflow (MissionFSM/TurnPick) 가 정함 — 이 부호는 못 정했을 때의 대체값
%    빨강·초록 우현, 노랑 좌현.
%    |p_c| 0.5 — 오프라인 비교: 0.15 는 궤적이 네모꼴로 출렁여 부표 2.8 m 까지 다가감,
%    0.3/0.4/0.5 에서 원에 붙은 뒤 헤딩 RMS 9~15 / 4~9 / 3~6°, 최근접 4.0 / 4.5 / 4.9 m
%    (요레이트 피드포워드를 넣은 뒤의 값. W08 게인 그대로면 0.5 도 정상오차 때문에 반경이 벌어짐)
pc_abs = 0.5;
loiter_tab = [ course.red     5.0  +pc_abs  1.05  course.green;
               course.green   5.0  +pc_abs  1.05  course.yellow;
               course.yellow  5.0  -pc_abs  1.05  -9.5 -20.5 ];

%% 6. 구간표 — Stateflow 상태 번호(task) 하나가 한 줄
%    [mode u_ref i0 i1 hold행 선회행 Delta R]
%    mode : 0 대기 · 1 LOS · 2 선회 · 3 위치유지 · 4 접안 · 5 LOS+회피
task_names = {'Gates','WP1_Hold','ToDock','Dock','DockOut','TurnWest','ToRed', ...
              'Search_Red','Search_Green','Search_Yellow','ToWP2','WP2_Hold', ...
              'Obstacle','ExitGate','Finish'};
%    속력 — 오프라인 447 s (B4 의 7 분 30 초 안). 1.0/0.8 로 두면 518 s
%    탐색 선회 1.0 -> 1.2 m/s (2026-12-12) — VRX 가 오프라인보다 구간마다 1~4 s 더 걸려 456.9 s 로 B4 를 넘김
task_tab = [ 1  1.2   1  8  0 0  6.0 2.0;    %  1 항로추종 — 게이트 여섯
             3  0.0   0  0  1 0  0   0  ;    %  2 위치유지 WP1
             1  0.8   9  9  0 0  4.0 1.5;    %  3 도킹 앞으로
             4  0.0   0  0  0 0  0   0  ;    %  4 도킹 — 접근 · 자세 · 옆걸음
             3  0.0   0  0  2 0  0   0  ;    %  5 옆걸음으로 빠져나옴 (선수 동쪽 그대로)
             3  0.0   0  0  3 0  0   0  ;    %  6 제자리에서 서쪽으로 — 동쪽을 본 채 LOS 로 돌면 WP1 부표를 침
             1  1.5  10 10  0 0  6.0 2.0;    %  7 탐색으로
             2  1.2   0  0  0 1  0   0  ;    %  8 빨강 우현
             2  1.2   0  0  0 2  0   0  ;    %  9 초록 우현
             2  1.2   0  0  0 3  0   0  ;    % 10 노랑 좌현
             1  1.5  11 11  0 0  6.0 2.5;    % 11 WP2 로
             3  0.0   0  0  4 0  0   0  ;    % 12 위치유지 WP2
             5  1.0  12 13  0 0  4.0 2.5;    % 13 장애물회피 — 진입 게이트 -> 종료 게이트 (사이 길은 격자 계획기)
             1  1.0  14 14  0 0  6.0 2.0;    % 14 종료 게이트 통과
             3  0.0   0  0  5 0  0   0  ];   % 15 끝
n_task = size(task_tab, 1);

%% 7. 접안 — [접안점북 접안점동 자세rad 접근거리 접안쪽 접근반경 완료반경 정지초]
%    자세 90° (선수 동쪽). 접근점은 남쪽, 배는 **좌현 쪽(북)으로** 옆걸음 — berth_side +1 (검증값)
dock_q = [dock_n; bay_e; pi/2; L_app; +1; 1.5; 1.0; 3.0];
sway_u_tol = 0.08;      % 옆걸음을 시작하는 전후속력 문턱 [m/s] — B3 의 |u| <= 0.25 를 지키려고 (검증: 문턱 없으면 0.49)
sway_e_tol = 3;         % 옆걸음을 시작하는 자세오차 문턱 [deg]

%% 8. 제어 게인 — W08 실습 E (W06 6단) 그대로
Kp_psi = 1200;  Kd_psi = 600;      % 선수각 P–D — W08 의 400/200 은 반경 5 m 선회에서 정상오차 18° (Nr*r / Kp)
                                   %   1200/600 : wn 1.36 rad/s · zeta 0.8 (Izz 653, Nr 800)
r_ff_on = 1;                       % 요레이트 피드포워드 — 선회 중 Nr*r_ref 를 미리 줌 (0 이면 끔)
ref_prm = [3.0, 1.0, 20*pi/180];   % 선수각 기준 모델 [wn rad/s, zeta, r_max rad/s] — 지령이 튀는 것을 고르게 (D4)
%    wn 훑기 (오프라인, 2026-12-12): 0.8 은 너무 늦어 선회 원이 부표 2.5 m 까지 오그라들고 접촉 2 회.
%    1.5 / 2.5 / 4 / 6 에서 D4 2.05 / 1.80 / 1.88 / 2.12°, 날 지령 대비 7.7 / 3.9 / 2.7 / 2.6° — 3 으로 둠
Kp_u   = 300;   Ki_u   = 100;      % 서지 PI
Kp_v   = 300;   Ki_v   = 100;      % 스웨이 PI
Kp_x = 0.4;     Kp_y = 0.4;        % 위치 P
u_max = 1.5;    v_max = 0.6;       % 위치 고리 속도 지령 포화
Kb   = Ki_u / Kp_u;                % 역계산 안티와인드업

%% 9. 배와 추진기 — W08 와 같음
half_beam = 1.027135;   F_max = 500;   l_bow = 0.75;   F_bow_max = 250;   bow_on = 1;
m_usv = 211;   Izz = 653;   Xu = 100;  Xuu = 150;  Yv = 100;  Yvv = 100;  Nr = 800;  Nrr = 800;
k_prop    = 1000 * 0.004422 * 0.2^4;
n_max     = sqrt(F_max / k_prop);
n_bow_max = sqrt(F_bow_max / k_prop);
tau_n     = 0.30;
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];

%% 10. 회피 이음새 (W09)
oa_timeout = 0.5;        % /vfh/command 를 몇 초 못 받으면 LOS 로 되돌림 [s]

%% 10-1. 게이트 카메라 (요구조건 3-1 — 적·녹 쌍의 중심 방위를 따라감)
%    perception/gate_detector.py 가 /tp/gate 로 "선수 기준 중심 방위" 를 냄. 쓰는 구간은 아래 둘뿐
cam_tasks    = [find(strcmp(task_names,'Gates')), find(strcmp(task_names,'ExitGate'))];
cam_gate_max = 35*pi/180;  % 카메라 선수각이 LOS(지도) 선수각과 이보다 더 다르면 버림 — 엉뚱한 쌍 막기
cam_w   = 0.5;   % 카메라 보정의 무게 — LOS 선수각에 (카메라 - LOS) 의 이만큼을 더함
cam_tau = 1.0;   % 그 보정이 따라가는 시상수 [s] — 쌍이 깜박여도 지령이 튀지 않게
cam_flick = 0;   % 오프라인 시험용 — 1 이면 가짜 카메라가 0.5 s 마다 깜박임
cam_timeout  = 0.5;        % /tp/gate 를 이만큼 못 받으면 카메라를 끊고 LOS 로 [s]
%    오프라인 가짜 카메라 — 지도 위 부표를 카메라 자리에서 보이는 대로 (화각 · 거리 · 쌍 규칙은 파이썬과 같게)
cam_prm = [1.0, 40*pi/180, 2.5, 25];   % [선체 중심에서 앞으로 m, 반화각 rad, 최소 거리 m, 최대 거리 m]
%    [북 동] — 게이트 여섯의 빨강(동쪽) · 초록(서쪽), 장애물 진입 게이트, 종료 게이트
cam_red = [-26 4.5; -20.5 7.1; -15 7.1; -9.5 4.5; -4 1.9; 1.5 1.9; -10 -30; -34 -70];
cam_grn = [-26 -4.5; -20.5 -1.9; -15 -1.9; -9.5 -4.5; -4 -7.1; 1.5 -7.1; -20 -30; -44 -70];

%% 10-2. 탐색 부표 색 -> 선회 방향 (search_detector.py -> SearchSelect/BuoyGate 한 표 -> Stateflow MissionFSM/TurnPick)
%    카메라가 본 가장 큰 부표의 색과 규정 5.2(6) 방향 한 비트(+1 우현 · −1 좌현)를 받아,
%    지도상 그 구간 부표 쪽(방위 허용 안 · 거리 안)일 때만 한 표. 같은 방향이 n 번 연속이면 확정
%    확정 전에는 부표 쪽으로 곧장 감 (방향을 모른 채 원에 붙지 않게). 원 반경 × 근접배 안까지 못 정하면 loiter_tab 부호로
%    [방위 허용 rad, 최소 거리, 최대 거리, 연속 일치 수, 근접배]
search_prm = [8*pi/180, 6, 35, 6, 1.5];
%    오프라인 가짜 카메라가 보는 부표 [북 동 색] — 색 1 빨강 · 2 초록 · 3 노랑 (탐색 셋 + 게이트 부표)
buoy_list = [course.red 1; course.green 2; course.yellow 3; ...
             cam_red, ones(size(cam_red,1),1); cam_grn, 2*ones(size(cam_grn,1),1)];

%% 10-3. GCS (요구조건 4-D1~D3) — TP_gcs_tp.m. 모니터링 전용: 지령을 내지 않고 읽기만 함
gcs_on = 1;              % 0 이면 창을 띄우지 않음 (모델은 그대로)
gcs_dt = 0.5;            % 다시 그리는 간격 [s, 모델 시간]
gcs_window = 120;        % 오른쪽 그래프에 보이는 시간 [s]
hold_radius = 5.0;       % 지도의 위치유지 링 반경 [m] (hold_tab 1 · 4 행의 판정반경)

%% 11. 시간 · 원점 · 초기값
Ts_ctrl = 0.05;
origin_north = 0;   origin_east = 0;            % 월드 좌표 그대로

%% 11-1. 항법 — GPS · IMU (요구조건 1 장: 구간 2·5 의 주 센서. 전 구간이 같은 항법을 씀)
%    GPS 위경도 -> 북·동 [m]  (요구조건 7-6 의 원점 · 국부 평면 환산)
%    안테나가 선체 중심 뒤 0.85 m · 위 1.30 m — IMU 자세(롤 · 피치 · 요)로 돌린 이 팔 길이를 빼 선체 중심으로 옮김
%    (높이 1.30 m 라 물결에 롤이 5° 만 흔들려도 안테나가 옆으로 0.11 m 움직임)
%    속도 u · v — 선체 중심 위치를 GPS 시각으로 미분 -> 1 차 저역 (tau_v)
%    선수각 · 요레이트 — IMU 자세(ENU 기준) · 자이로 z.  자이로는 잡음 0.009 rad/s 라 1 차 저역 (tau_r)
%    가제보 참값 오도메트리는 판정 · 항법 오차를 재는 데만 씀 (제어에는 쓰지 않음)
nav_prm = [35.1862095, 128.5665903, 9.0136e-6, 1.0979e-5, 0.85, 0.30, 0.10, origin_north, origin_east, 1.30];
%          [위도0       경도0        deg/m 북   deg/m 동   안테나 뒤  tau_v  tau_r  원점 북       원점 동      안테나 높이]
hold_spd_tau = 1.0;      % 위치유지 정지 판정에 쓰는 속력의 저역 시정수 [s] — GPS 미분 속도의 물결 흔들림을 걸러냄
gyro_bias_sim = 0.005;   % 오프라인 가짜 IMU 의 자이로 바이어스 [rad/s] (가제보 IMU 의 bias_stddev)
x0 = [0; 0; 0; course.start(1); course.start(2); 0];   % 오프라인 — 출발선, 북향
finish_hold_s = 10;      % Finish 에 들어간 뒤 몇 초 뒤 멈출 것인가
T_stop = 900;            % 제한시간 15 분

%% 12. 실행 상한 · 페이싱
T_stop_vrx = T_stop;     % VRX 실행 상한 [s] — Finish 에 들면 AutoStop 이 먼저 멈춤
rtf_probe_s = 10;        % VRX 실행 직전 RTF 를 잴 시간 [s]

%% 13. 장애물 기하 — 판정 · 그림용 (부표 · 돔 · 기둥 · 방벽 · 도크 벽)
C = TP_course();

%% 14. 모델 — 없거나 생성 스크립트보다 오래됐으면 다시 만든다. 열려 있으면 그대로 둔다
tp_models = {'TP_0_offline', 'TP_1_vrx'};
tp_src = dir(fullfile(tp_dir, 'build_tp_models.m'));
tp_stale = false;
for tp_k = 1:numel(tp_models)
    tp_f = dir(fullfile(tp_dir, [tp_models{tp_k} '.slx']));
    tp_stale = tp_stale || isempty(tp_f) || tp_f.datenum < tp_src.datenum;
end
if tp_stale && ~any(cellfun(@bdIsLoaded, tp_models))   % 돌고 있는 모델을 지우지 않게 — 열려 있으면 건너뜀
    fprintf('setup — 모델이 없거나 build_tp_models.m 보다 오래됨 -> 다시 만든다\n');
    build_tp_models;
end
for tp_k = 1:numel(tp_models)
    if ~bdIsLoaded(tp_models{tp_k}), load_system(fullfile(tp_dir, [tp_models{tp_k} '.slx'])); end
end

%    미리 컴파일 — 첫 sim 에서 MATLAB Function · Stateflow 코드를 만드느라 30 여 초가 든다.
%    여기서 한 번 해 두면 run 파일의 첫 실행도 두 번째처럼 짧다 (InitFcn 에서 불릴 때는 건너뜀)
tp_warmup = true;
if tp_warmup && ~any(cellfun(@(m) ~strcmp(get_param(m, 'SimulationStatus'), 'stopped'), tp_models))
    tp_w = tic;
    set_param('TP_0_offline', 'SimulationCommand', 'update');
    fprintf('setup — 오프라인 모델 미리 컴파일 %.0f s\n', toc(tp_w));
end

%% 15. ROS 도메인 — Simulink 블록은 프로필 Domain ID, ros2* 함수는 환경변수를 본다. 프로필 값으로 맞춤
ros_domain_id = '7';
try
    tp_prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
    if ~isempty(tp_prof) && isfield(tp_prof{1}, 'DomainID')
        ros_domain_id = num2str(double(tp_prof{1}.DomainID));
    end
catch
end
setenv('ROS_DOMAIN_ID', ros_domain_id);

%% 16. 실행 설정 — StopTime · 페이싱은 SimulationInput 으로만 준다 (.slx 를 바꾸지 않게)
in_off = Simulink.SimulationInput('TP_0_offline');
in_off = in_off.setModelParameter('StopTime', num2str(T_stop));
in_vrx = Simulink.SimulationInput('TP_1_vrx');
in_vrx = in_vrx.setModelParameter('StopTime', num2str(T_stop_vrx), 'EnablePacing', 'on', 'PacingRate', '1');
tp_results = fullfile(tp_dir, 'results');
if ~isfolder(tp_results), mkdir(tp_results); end

clear tp_k tp_f tp_src tp_stale tp_prof tp_w
tp_ready = true;
fprintf('setup — 구간 %d 개 · 웨이포인트 %d 개 · 도킹 %s (동 %+.1f) · 모델 2 개 로드 · ROS_DOMAIN_ID %s\n', ...
        n_task, numel(wp_north), dock_target, bay_e, ros_domain_id);
