function build_tp_models()
% BUILD_TP_MODELS  텀프로젝트 종합임무 모델 두 개를 코드로 만든다.
%
%     TP_0_offline.slx   오프라인 쌍둥이 — 가제보 없이 운동모델로 돈다 (논리 · 경로 확인용)
%     TP_1_vrx.slx       VRX 연동 — 추력 셋을 내고 오도메트리를 받는다 (채점 시행용)
%
%   >> setup; build_tp_models
%
%   신호 사슬 (왼쪽 -> 오른쪽)
%     Guidance ─> Mission ─> OuterLoop ─> InnerLoop ─> Thrusters ─> MotionModel | Gazebo
%     (유도 넷)   (Stateflow  (위치 P)     (속도 PI 둘 · 선수각 P–D · 3 추진기 배분)
%                 + 모드 선택)
%
%   주차 모델을 **불러 쓰지 않는다.** 같은 구조를 이 빌더가 처음부터 다시 짓는다
%     Guidance   LosGuide (W05 LOS) · LoiterGuide (W07 벡터필드 + 바퀴 셈)
%                HoldGuide (W06 위치유지 + 5 초 판정) · BerthGuide (W06/W08 접안 3단계)
%     Mission    Stateflow 차트 하나가 열네 구간을 차례로 돌림 (W08 을 늘린 것)
%     OuterLoop · InnerLoop · Thrusters · MotionModel   W08 실습 E 와 식 · 게인이 같다
%     AvoidSeam  W09 이음새 — /vfh/command · /vfh/oa_flag 를 받아 Mission 에 넘김
%     NavGpsImu  항법 — GPS 위경도(안테나 0.85 m 보정) · IMU 자세 · 자이로 -> x_n y_n psi u v r (참값은 x_t … 판정용)
%     GateSeam   게이트 카메라 이음새 — /tp/gate (적·녹 쌍 중심 방위) · 오프라인은 FakeCam 이 대신
%     SearchSelect 탐색 부표 한 표 — 부표 색 -> 방향 (/tp/buoy · 오프라인 FakeBuoy). 확정은 MissionFSM/TurnPick -> LoiterGuide
%     BaySelect  베이 한 표 — 지정 표식 방위(/tp/placard · 오프라인 FakePlacard) -> 베이 번호. 확정은 MissionFSM/BayPick -> BaySub
%   Stateflow 차트는 Mission/MissionFSM **하나**뿐 (C1) — 병렬 영역 Mission · BayPick · TurnPick
%
%   되먹임과 단계 사이 신호는 전부 **Goto/From 태그**다 (태그 이름 = 신호 이름)

here = fileparts(mfilename('fullpath'));
cd(here);
addpath(fullfile(here, 'tools'));   % 블록 그리기 도우미 — 강의 _tools 의 사본 (저장소 하나로 돌게)
if evalin('base', '~exist(''task_tab'',''var'')'), evalin('base', 'setup'); end

build_one('TP_0_offline', false);
build_one('TP_1_vrx',     true);
fprintf('완료 — TP_0_offline.slx · TP_1_vrx.slx\n');
end

% =====================================================================
function build_one(m, vrx)
try, close_system(m, 0); catch, end
if exist([m '.slx'], 'file'), delete([m '.slx']); end
new_system(m);
if vrx, load_system('ros2lib'); end
set_param(m, 'SolverType','Fixed-step', 'SolverName','ode4', 'FixedStep','Ts_ctrl', ...
             'StopTime','T_stop', 'SimulationMode','normal');

X = [100 700 1300 1900 2500 3100];      % 단계마다 열 하나
addGuidance(m,  [X(1) 100]);
addMission(m,   [X(2) 100]);
addOuterLoop(m, [X(3) 100]);
addInnerLoop(m, [X(4) 100]);
addThrusters(m, [X(5) 100]);

feed(m, 'Guidance',  {'x_n','y_n','psi','u','v','task_d','bay_k','tdir'});
emit(m, 'Guidance',  {'psi_los','psi_lo','href','dref','flags','y_e','turns','phase','d_c','goal','r_lo'});
feed(m, 'Mission',   {'flags','nav_ok','psi_los','psi_lo','href','dref','psi_oa','u_oa','oa','x_n','y_n','psi','r_lo','cam_b','cam_ok', ...
                      'plc_k','s_vote','s_near','s_islo','s_fb','s_tk'});
emit(m, 'Mission',   {'psi_cmd','u_ref','x_ref','y_ref','gate_p','gate_u','task','mode','task_d','r_cmd','cam_used', ...
                      'bay_k','bay_lock','tdir','s_lock'});
%  기준 모델 — 유도가 낸 선수각(psi_cmd)이 웨이포인트 · 카메라 · 모드 전환에서 튀는 것을 2 차 필터로 고르게 하고,
%  그 미분(r_ref)을 이너 루프 피드포워드로 넘김. 이너 루프의 지령은 psi_ref (D4 가 보는 것)
addRefModel(m, [X(3) 650]);
feed(m, 'RefModel',  {'psi_cmd','r_cmd','psi','nav_ok','gate_u'});
%  베이 선택 (Stateflow) — 지정 표식의 방위(plc_b)로 어느 베이인지 정해 유도(접안 · 빠져나옴)에 넘김
addBaySelect(m, [X(2) 760]);
feed(m, 'BaySelect', {'plc_b','plc_ok','x_n','y_n','psi'});
emit(m, 'BaySelect', {'plc_k'});
%  탐색 선회 방향 (Stateflow) — 부표 색이 정한 방향 한 비트를 그 구간 부표와 맞춰 확정해 LoiterGuide 에 넘김
addSearchSelect(m, [X(2) 1010]);
feed(m, 'SearchSelect', {'buoy_b','buoy_dir','buoy_ok','x_n','y_n','psi','task_d'});
emit(m, 'SearchSelect', {'s_vote','s_near','s_islo','s_fb','s_tk'});
emit(m, 'RefModel',  {'psi_ref','r_ref'});
feed(m, 'OuterLoop', {'x_ref','y_ref','x_n','y_n','psi','gate_p','gate_u','u_ref'});
emit(m, 'OuterLoop', {'u_cmd','v_cmd'});
feed(m, 'InnerLoop', {'u_cmd','u','v_cmd','v','psi_ref','psi','r','gate_p','r_ref'});
emit(m, 'InnerLoop', {'FL_cmd','FR_cmd','FB_cmd'});
feed(m, 'Thrusters', {'FL_cmd','FR_cmd','FB_cmd'});
emit(m, 'Thrusters', {'FL','FR','FB'});

nav = {'x_n','y_n','psi','u','v','r','beta','nav_ok'};
tru = {'x_t','y_t','psi_t','u_t','v_t','r_t','beta_t','ok_t'};   % 참값 — 판정 · 항법 오차용 (제어에 안 씀)
sen = {'s_gnew','s_lat','s_lon','s_gt','s_inew','s_qx','s_qy','s_qz','s_qw','s_wz'};   % GPS · IMU 원자료
if ~vrx
    addMotionModel(m, [X(6) 100]);
    feed(m, 'MotionModel', {'FL','FR','FB'});
    %  센서 표본화 — 운동모델은 연속, 제어는 Ts_ctrl 이산. ZOH 가 그 경계다.
    %  유도 함수들이 persistent 기억을 쓰므로 소단계(ode4 의 4 번)마다 깨지 않게 한다
    for k = 1:7
        p = port_xy(m, 'MotionModel', 'Outport', k);
        z = sprintf('ZOH_%s', tru{k});
        add_block('simulink/Discrete/Zero-Order Hold', [m '/' z], ...
                  'Position', [p(1)+60 p(2)-12 p(1)+90 p(2)+12], 'SampleTime','Ts_ctrl');
        add_line(m, sprintf('MotionModel/%d', k), [z '/1']);
        G(m, tru{k}, p(1)+130, p(2)-11);
        add_line(m, [z '/1'], ['Go_' tru{k} '/1']);
    end
    %  회피기 — 오프라인에는 라이다가 없다. FakeAvoid 가 지도 길(obs_ref)을 따라 회피 지령 꼴(psi_oa · u_oa · oa)을 냄
    addFakeAvoid(m, [X(6) 750]);
    feed(m, 'FakeAvoid', {'x_n','y_n','task_d'});
    emit(m, 'FakeAvoid', {'psi_oa','u_oa','oa'});
    %  카메라 — 오프라인에는 카메라가 없다. 지도 위 부표를 카메라 자리에서 본 대로 방위를 낸다
    addFakeCam(m, [X(6) 1000]);
    feed(m, 'FakeCam', {'x_n','y_n','psi'});
    emit(m, 'FakeCam', {'cam_b','cam_ok'});
    addFakePlacard(m, [X(6) 1800]);
    feed(m, 'FakePlacard', {'x_n','y_n','psi'});
    emit(m, 'FakePlacard', {'plc_b','plc_ok'});
    addFakeBuoy(m, [X(6) 2050]);
    feed(m, 'FakeBuoy', {'x_n','y_n','psi'});
    emit(m, 'FakeBuoy', {'buoy_b','buoy_dir','buoy_ok'});
    %  항법 — 운동모델 참값으로 가짜 GPS(안테나 자리 위경도) · IMU(자세 · 자이로+바이어스) 를 만들어
    %  가제보와 **같은 항법 블록**에 넣는다
    addFakeGpsImu(m, [X(6) 1250]);
    feed(m, 'FakeGpsImu', {'x_t','y_t','psi_t','r_t'});
    emit(m, 'FakeGpsImu', sen);
    addNavGpsImu(m, [X(6) 1550]);
    feed(m, 'NavGpsImu', sen);
    emit(m, 'NavGpsImu', nav);
else
    add_cmd_publisher(m, [X(6) 100], {'/wamv/thrusters/left/thrust', ...
        '/wamv/thrusters/right/thrust', '/wamv/thrusters/bow/thrust'}, 'Ts_ctrl', {'FL','FR','FB'});
    feed(m, 'CmdPublisher', {'FL','FR','FB'});
    %  참값 오도메트리 — 판정 · 항법 오차용으로만 (태그 x_t …). 제어는 GPS · IMU 항법(x_n …)을 씀
    add_pose_subscriber(m, [X(6) 500], '/wamv/sensors/position/ground_truth_odometry', ...
                        'Ts_ctrl', navCode(), tru);
    emit(m, 'PoseSubscriber', tru);
    %  구독 큐 깊이 — 기본 10 이면 메시지가 밀려 쌓여 옛것을 읽음 (2026-12-12: 0.4 s 까지 늦음). 1 = 늘 최신
    set_param([m '/PoseSubscriber/OdomSub'], 'QOSDepth','1');
    addGpsImuSub(m, [X(6) 2000]);
    emit(m, 'GpsImuSub', sen);
    addNavGpsImu(m, [X(6) 2300]);
    feed(m, 'NavGpsImu', sen);
    emit(m, 'NavGpsImu', nav);
    addAvoidSeam(m, [X(6) 900]);
    emit(m, 'AvoidSeam', {'psi_oa','u_oa','oa'});
    addGoalPublisher(m, [X(6) 1150]);
    addModePublisher(m, [X(6) 1300]);
    addGateSeam(m, [X(6) 1750]);
    emit(m, 'GateSeam', {'cam_b','cam_ok'});
    addPointSeam(m, [X(6) 2600], 'PlacardSeam', '/tp/placard', {'plc_b','plc_ok'});
    emit(m, 'PlacardSeam', {'plc_b','plc_ok'});
    addBuoySeam(m, [X(6) 2850]);
    emit(m, 'BuoySeam', {'buoy_b','buoy_dir','buoy_ok'});
end

addLivePlots(m, [X(1) 1100]);
addGcs(m,       [X(1) 1300]);
addAutoStop(m,  [X(2) 1300]);
add_logging_box(m, ...
    {'task','mode','x_n','y_n','psi','u','v','r','psi_ref','u_cmd','v_cmd','x_ref','y_ref', ...
     'FL','FR','FB','phase','turns','oa','d_c','y_e','gate_p','gate_u','cam_used','cam_ok','x_t','y_t','psi_t','u_t','v_t','psi_cmd','bay_k','bay_lock','plc_ok','tdir','s_lock'}, ...
    {'task','mode','x_n','y_n','psi','u','v','r','psi_ref','u_cmd','v_cmd','x_ref','y_ref', ...
     'FL','FR','FB','phase','turns','oa','d_c','y_e','gate_p','gate_u','cam_used','cam_ok','x_t','y_t','psi_t','u_t','v_t','psi_cmd','bay_k','bay_lock','plc_ok','tdir','s_lock'}, [X(3) 1100], 'Ts_ctrl');

if vrx
    t = 'TP_1_vrx — 텀프로젝트 종합임무 (VRX). 실행: bash run_all.sh 뒤 Run (또는 TP_vrx_run)';
else
    t = 'TP_0_offline — 텀프로젝트 종합임무 (오프라인 쌍둥이). 실행: Run (또는 TP_offline_run)';
end
add_block('built-in/Note', [m '/title'], 'Position', [100 20], 'Text', [t newline ...
    'Guidance -> Mission(Stateflow) -> OuterLoop -> InnerLoop -> Thrusters -> ' ...
    ternary(vrx, 'Gazebo', 'MotionModel') newline ...
    '구간표 task_tab · 유지점 hold_tab · 선회 loiter_tab · 접안 dock_q 는 setup.m 에 있음']);
set_param(m, 'InitFcn', ['if ~exist(''task_tab'',''var''), setup; end; ' ...
                         'if exist(''gcs_on'',''var'') && gcs_on, TP_gcs_tp(''init''); end']);
%  Run 을 눌러 돌렸을 때도 같은 결과가 남게 — 끝나면 판정 · 보고서 · 그림 (요구조건 4-E2)
tag = ternary(vrx, 'vrx', 'offline');
sf = sprintf(['if ~(exist(''tp_in_runfile'',''var'') && tp_in_runfile), ' ...
              'tp_tm = timer(''StartDelay'',2,''TimerFcn'',@(o,~) TP_after_run(o,''%s'')); start(tp_tm); end'], tag);
if vrx
    sf = ['TP_stop_thrusters; ' sf];
    %  가제보는 실시간으로 돈다 — 페이싱 1 (TP_vrx_run 은 실측 RTF 로 덮어씀)
    set_param(m, 'EnablePacing', 'on', 'PacingRate', 1);
end
set_param(m, 'StopFcn', sf);
save_system(m);  close_system(m);
fprintf('  %s 생성\n', m);
end

% =====================================================================
% 1단 · GUIDANCE — 유도 넷이 동시에 돈다. 어느 것을 쓸지는 Mission 이 고른다
% =====================================================================
function addGuidance(m, xy)
ss = add_subsys(m, 'Guidance', [xy(1) xy(2) xy(1)+200 xy(2)+520], ...
        {'x_n','y_n','psi','u','v','task_d','bay_k','tdir'}, ...
        {'psi_los','psi_lo','href','dref','flags','y_e','turns','phase','d_c','goal','r_lo'}, ...
        gnc_colour('guidance'));
fn = {'LosGuide','LoiterGuide','HoldGuide','BerthGuide'};
for k = 1:4
    add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/' fn{k}], ...
              'Position', [500 60+(k-1)*330 720 330+(k-1)*330]);
end
sl_fcn(ss, 'LosGuide',    losCode());
sl_fcn(ss, 'LoiterGuide', loiterCode());
sl_fcn(ss, 'HoldGuide',   holdCode());
sl_fcn(ss, 'BerthGuide',  berthCode());

cs = {'TT','task_tab'; 'WN','wp_north'; 'WE','wp_east'; 'LT','loiter_tab'; ...
      'HT','hold_tab'; 'HTau','hold_spd_tau'; 'DQ','dock_q'; 'SW','[sway_u_tol; sway_e_tol]'; 'Ts','Ts_ctrl'; ...
      'BAYS','course.bays_e'};
for k = 1:size(cs,1)
    add_block('simulink/Sources/Constant', [ss '/' cs{k,1}], ...
              'Position', [300 1450+k*50 400 1475+k*50], 'Value', cs{k,2});
end
% 입력 — LosGuide(x, y, task, tt, wn, we)
L = @(a,b) add_line(ss, a, b, 'autorouting','on');
L('x_n/1','LosGuide/1'); L('y_n/1','LosGuide/2'); L('task_d/1','LosGuide/3');
L('TT/1','LosGuide/4');  L('WN/1','LosGuide/5');  L('WE/1','LosGuide/6');
% LoiterGuide(x, y, task, tt, lt)
L('x_n/1','LoiterGuide/1'); L('y_n/1','LoiterGuide/2'); L('task_d/1','LoiterGuide/3');
L('TT/1','LoiterGuide/4');  L('LT/1','LoiterGuide/5');  L('tdir/1','LoiterGuide/6');
% HoldGuide(x, y, u, v, psi, task, tt, ht, Ts)
L('x_n/1','HoldGuide/1'); L('y_n/1','HoldGuide/2'); L('u/1','HoldGuide/3'); L('v/1','HoldGuide/4');
%  고른 베이를 접안점(dock_q 2 번) · 빠져나온 자리(hold_tab 2 · 3 행)에 끼워 넣음
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/BaySub'], 'Position', [500 1400 680 1520]);
sl_fcn(ss, 'BaySub', strjoin({
  'function [q, h] = BaySub(k, dq, ht, bays)'
  '%#codegen'
  '%  k = BaySelect 가 고른 베이 번호 (1 서 · 2 가운데 · 3 동)'
  'q = dq;  h = ht;'
  'kk = min(max(round(k), 1), numel(bays));'
  'q(2) = bays(kk);  h(2, [2 5]) = bays(kk);  h(3, [2 5]) = bays(kk);'}, newline));
L('bay_k/1','BaySub/1');  L('DQ/1','BaySub/2');  L('HT/1','BaySub/3');  L('BAYS/1','BaySub/4');
L('psi/1','HoldGuide/5'); L('task_d/1','HoldGuide/6'); L('TT/1','HoldGuide/7'); L('BaySub/2','HoldGuide/8');
L('Ts/1','HoldGuide/9');  L('HTau/1','HoldGuide/10');
% BerthGuide(x, y, psi, u, v, task, tt, q, sw, Ts)
L('x_n/1','BerthGuide/1'); L('y_n/1','BerthGuide/2'); L('psi/1','BerthGuide/3');
L('u/1','BerthGuide/4');   L('v/1','BerthGuide/5');   L('task_d/1','BerthGuide/6');
L('TT/1','BerthGuide/7');  L('BaySub/1','BerthGuide/8');  L('SW/1','BerthGuide/9'); L('Ts/1','BerthGuide/10');  L('HTau/1','BerthGuide/11');

% 완료 깃발 넷을 한 묶음으로 — [at_end; hold_ok; loop_ok; dock_ok]
add_block('simulink/Signal Routing/Mux', [ss '/MuxFlags'], 'Inputs','4', ...
          'Position', [900 600 905 760]);
L('LosGuide/3','MuxFlags/1'); L('HoldGuide/2','MuxFlags/2');
L('LoiterGuide/4','MuxFlags/3'); L('BerthGuide/3','MuxFlags/4');

L('LosGuide/1','psi_los/1');   L('LoiterGuide/1','psi_lo/1');
L('HoldGuide/1','href/1');     L('BerthGuide/1','dref/1');
L('MuxFlags/1','flags/1');     L('LosGuide/2','y_e/1');
L('LoiterGuide/3','turns/1');  L('BerthGuide/2','phase/1');
L('HoldGuide/3','d_c/1');      L('LosGuide/4','goal/1');
L('LoiterGuide/2','r_lo/1');
Simulink.BlockDiagram.arrangeSystem(ss);
sl_note(ss, 'n_g', ['유도 넷 — 구간표(task_tab)의 task_d 행을 읽어 자기 차례일 때만 계산한다' newline ...
    'LosGuide  W05 LOS. 구간에 들어선 자리에서 i0 번 점으로 첫 다리를 긋고 i1 번 점에서 at_end' newline ...
    'LoiterGuide  W07 벡터필드. 바퀴를 세고, 다음 목표 쪽을 바라보는 자리에서 loop_ok' newline ...
    'HoldGuide  위치유지. 판정 원 안 · 정지속력 이하가 유지초 이어지면 hold_ok' newline ...
    'BerthGuide  접근 -> 자세 -> 순수 옆걸음 -> 완료. 완료 뒤 정지가 이어지면 dock_ok'], 80, 1900);
end

function c = losCode()
c = strjoin({
'function [psi_los, y_e, at_end, goal] = LosGuide(x, y, task, tt, wn, we)'
'%#codegen'
'%  LOS 유도 (W05). 구간표의 i0..i1 웨이포인트를 차례로 쫓는다.'
'%  첫 다리는 그 구간에 들어선 자리에서 i0 번 점까지다 — 구간마다 출발점이 다르기 때문.'
'%  점을 지났는지는 수락반경 R 또는 다리 길이를 넘긴 것(along-track)으로 본다.'
'persistent k sN sE last done'
'if isempty(k), k = 1; sN = x; sE = y; last = -1; done = 0; end'
'psi_los = 0;  y_e = 0;  at_end = 0;  goal = [x; y];'
't = round(task);'
'if t < 1 || t > size(tt,1), last = t; return; end'
'md = tt(t,1);'
'if md ~= 1 && md ~= 5, last = t; return; end'
'i0 = tt(t,3);  i1 = tt(t,4);  Dl = tt(t,7);  R = tt(t,8);'
'if t ~= last'
'    k = i0;  sN = x;  sE = y;  done = 0;  last = t;'
'    %  들어선 자리가 i0 번 점에서 4 m 안이면 그 점은 지난 것으로 침 — 첫 다리가 i0 -> i0+1 선이 됨'
'    %  (2026-12-15 VRX: 배를 일찍 풀어 출발선에서 서쪽으로 1.8 m 밀린 채 시작하자, 1.8 m 옆의 출발점을'
'    %   찾아 동쪽으로 +110 도 돌다가 1 번 게이트 빨강 부표에 부딪침. 이제는 출발선->1 번 게이트 선에 LOS 로 붙음)'
'    if i0 < i1 && sqrt((wn(i0) - x)^2 + (we(i0) - y)^2) < 4'
'        sN = wn(i0);  sE = we(i0);  k = i0 + 1;'
'    end'
'end'
'if k == i0'
'    pN = sN;  pE = sE;'
'else'
'    pN = wn(k-1);  pE = we(k-1);'
'end'
'tN = wn(k);  tE = we(k);'
'Lg = sqrt((tN - pN)^2 + (tE - pE)^2);'
'pp = atan2(tE - pE, tN - pN);'
'y_e = -(x - pN)*sin(pp) + (y - pE)*cos(pp);'
's   =  (x - pN)*cos(pp) + (y - pE)*sin(pp);'
'c   = pp - atan(y_e / Dl);'
'psi_los = atan2(sin(c), cos(c));'
'if sqrt((tN - x)^2 + (tE - y)^2) <= R || s >= Lg'
'    if k < i1, k = k + 1; else, done = 1; end'
'end'
'at_end = done;'
'goal = [tN; tE];'
}, newline);
end

function c = loiterCode()
c = strjoin({
'function [psi_lo, r_lo, turns, loop_ok] = LoiterGuide(x, y, task, tt, lt, tdir)'
'%#codegen'
'%  원 궤도 벡터필드 (W07, 식 30) — chi = theta + atan2(pc*r, -(r - rd))'
'%  pc 부호가 방향: + 시계(우현선회), - 반시계(좌현선회).'
'%  theta = atan2(동, 북) 이 시계방향으로 늘므로, 바퀴는 pc 와 같은 부호로 셀 때만 인정한다.'
'%  다 돈 뒤에도 **다음 목표 쪽을 바라보는 자리**(±35°)까지 돌고 나서 빠진다 —'
'%  아무 자리에서나 빠지면 다음 목표로 가는 길이 이 부표를 가로지른다.'
'%  r_lo — 궤도 위에서 필요한 요레이트 sign(pc)*U/rd. InnerLoop 피드포워드로 감'
'%  tdir — SearchSelect 가 부표 색으로 확정한 방향 (+1 우현 · −1 좌현 · 0 아직). 0 이면 부표 쪽으로 곧장'
'persistent last th_prev acc armed'
'if isempty(last), last = -1; th_prev = 0; acc = 0; armed = 0; end'
'psi_lo = 0;  r_lo = 0;  turns = 0;  loop_ok = 0;'
't = round(task);'
'if t < 1 || t > size(tt,1), last = t; return; end'
'if tt(t,6) < 0.5, last = t; return; end'
'Lr = lt(tt(t,6), :);'
'xc = Lr(1);  yc = Lr(2);  rd = Lr(3);  pc = abs(Lr(4))*sign(tdir);  nreq = Lr(5);  nx = Lr(6);  ny = Lr(7);'
'dx = x - xc;  dy = y - yc;'
'r = sqrt(dx*dx + dy*dy);'
'if r < 1e-6, r = 1e-6; end'
'th  = atan2(dy, dx);'
'if abs(tdir) < 0.5'
'    psi_lo = atan2(-dy, -dx);  last = t;  acc = 0;  armed = 0;  th_prev = th;  return'
'end'
'chi = th + atan2(pc*r, -(r - rd));'
'psi_lo = atan2(sin(chi), cos(chi));'
'if t ~= last'
'    last = t;  acc = 0;  armed = 0;  th_prev = th;'
'end'
'if armed < 0.5'
'    if abs(r - rd) <= 0.3*rd, armed = 1; end'
'    acc = 0;'
'else'
'    d = th - th_prev;'
'    d = atan2(sin(d), cos(d));'
'    acc = acc + d;'
'end'
'th_prev = th;'
'turns = acc / (2*pi);'
'r_lo = sign(pc) * tt(t,2) / rd;'
'if abs(turns) >= nreq && sign(turns) == sign(pc)'
'    bn = atan2(ny - yc, nx - xc);'
'    e  = atan2(sin(th - bn), cos(th - bn));'
'    if abs(e) < 35*pi/180, loop_ok = 1; end'
'end'
}, newline);
end

function c = holdCode()
c = strjoin({
'function [href, hold_ok, d_c] = HoldGuide(x, y, u, v, psi, task, tt, ht, Ts, tau)'
'%#codegen'
'%  위치유지 기준점 (W06 위치제어가 따라감) 과 판정.'
'%  ht 행 = [목표북 목표동 선수각deg 판정중심북 판정중심동 판정반경 정지속력 유지초 자세허용deg]'
'%  판정 — 판정 중심에서 판정반경 안 · 대지속력이 정지속력 이하 · 그것이 유지초 이어짐'
'%  대지속력은 GPS 미분값이라 물결에 흔들림 — 시정수 tau 의 1 차 저역을 거친 값으로 봄'
'persistent last tk sf'
'if isempty(last), last = -1; tk = 0; sf = 0; end'
'sf = sf + Ts/(tau + Ts)*(sqrt(u*u + v*v) - sf);'
'href = [x; y; 0];  hold_ok = 0;  d_c = 0;'
't = round(task);'
'if t < 1 || t > size(tt,1), last = t; tk = 0; return; end'
'if tt(t,5) < 0.5, last = t; tk = 0; return; end'
'if t ~= last, last = t; tk = 0; end'
'h = ht(tt(t,5), :);'
'href = [h(1); h(2); h(3)*pi/180];'
'd_c = sqrt((x - h(4))^2 + (y - h(5))^2);'
'okp = true;'
'if h(9) > 0, okp = abs(atan2(sin(psi - href(3)), cos(psi - href(3)))) <= h(9)*pi/180; end'
'if d_c <= h(6) && sf <= h(7) && okp'
'    tk = tk + Ts;'
'else'
'    tk = 0;'
'end'
'if tk >= h(8), hold_ok = 1; end'
}, newline);
end

function c = berthCode()
c = strjoin({
'function [dref, phase, dock_ok] = BerthGuide(x, y, psi, u, v, task, tt, q, sw, Ts, tau)'
'%#codegen'
'%  접안 기준점 3단계 (W06 TaskRef · W08 BerthRef) — 위치제어가 따라갈 점과 선수각.'
'%    0 접근점으로 (선수는 접근점을 봄)'
'%    1 접근점에 묶어 두고 부두 자세로 — 자세오차 < sw(2) 이고 **|u| < sw(1)** 일 때 넘어감'
'%      (속도 조건이 없으면 남은 전진속도가 옆걸음 첫 3 초에 실려 B3 의 |u| <= 0.25 를 넘음)'
'%    2 순수 옆걸음 — 기준점만 베이 안으로. 선수각 그대로'
'%    3 완료 — 선석을 지킴. 정지(0.1 m/s 이하)가 q(8) 초 이어지면 dock_ok'
'%  q = [접안점북 접안점동 자세 접근거리 접안쪽 접근반경 완료반경 정지초]'
'persistent ph last tk uf sf'
'if isempty(ph), ph = 0; last = -1; tk = 0; uf = 0; sf = 0; end'
'%  GPS 미분 속도는 물결에 흔들림 — 정지 · 멈춤 판정은 1 차 저역(시정수 tau) 거친 값으로'
'uf = uf + Ts/(tau + Ts)*(abs(u) - uf);  sf = sf + Ts/(tau + Ts)*(sqrt(u*u + v*v) - sf);'
'dref = [x; y; psi];  phase = 0;  dock_ok = 0;'
't = round(task);'
'if t < 1 || t > size(tt,1), last = t; ph = 0; tk = 0; return; end'
'if tt(t,1) ~= 4, last = t; ph = 0; tk = 0; return; end'
'if t ~= last, last = t; ph = 0; tk = 0; end'
'dx = q(1);  dy = q(2);  dpsi = q(3);  La = q(4);  sd = q(5);  Rd = q(6);  Rs = q(7);'
'ax = dx - sd*La*sin(dpsi);'
'ay = dy + sd*La*cos(dpsi);'
'da = sqrt((ax - x)^2 + (ay - y)^2);'
'if ph < 0.5'
'    xr = ax;  yr = ay;  pr = atan2(ay - y, ax - x);'
'    if da < Rd, ph = 1; end'
'elseif ph < 1.5'
'    xr = ax;  yr = ay;  pr = dpsi;'
'    e = atan2(sin(dpsi - psi), cos(dpsi - psi));'
'    if abs(e) < sw(2)*pi/180 && uf < sw(1) && da < Rd, ph = 2; end'
'elseif ph < 2.5'
'    xr = dx;  yr = dy;  pr = dpsi;'
'    if sqrt((dx - x)^2 + (dy - y)^2) < Rs, ph = 3; end'
'else'
'    xr = dx;  yr = dy;  pr = dpsi;'
'end'
'if ph > 2.5'
'    if sf < 0.1, tk = tk + Ts; else, tk = 0; end'
'end'
'if tk >= q(8), dock_ok = 1; end'
'dref = [xr; yr; pr];'
'phase = ph;'
}, newline);
end

% =====================================================================
% 2단 · MISSION — Stateflow 차트 하나 + 모드 선택
% =====================================================================
function addMission(m, xy)
tt = evalin('base', 'task_tab');   names = evalin('base', 'task_names');
ss = add_subsys(m, 'Mission', [xy(1) xy(2) xy(1)+200 xy(2)+620], ...
        {'flags','nav_ok','psi_los','psi_lo','href','dref','psi_oa','u_oa','oa','x_n','y_n','psi','r_lo','cam_b','cam_ok', ...
         'plc_k','s_vote','s_near','s_islo','s_fb','s_tk'}, ...
        {'psi_ref','u_ref','x_ref','y_ref','gate_p','gate_u','task','mode','task_d','r_ref','cam_used', ...
         'bay_k','bay_lock','tdir','s_lock'}, ...
        gnc_colour('mission'));

add_block('simulink/Signal Routing/Demux', [ss '/DmxFlags'], 'Outputs','4', ...
          'Position', [250 80 255 240]);
add_block('sflib/Chart', [ss '/MissionFSM'], 'Position', [400 60 620 300]);
S  = sfroot;
ch = S.find('-isa','Stateflow.Chart','Path',[ss '/MissionFSM']);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'Ts_ctrl';
%  차트 하나 (C1) — 병렬 영역 셋. 위에서부터 차례로 돈다 (실행 순서 1 · 2 · 3)
%    Mission  열다섯 구간을 차례로     BayPick  지정 표식 -> 베이 번호     TurnPick  부표 색 -> 선회 방향
%  BayPick · TurnPick 이 받는 것은 MATLAB 함수(BaySelect/PlcRay · SearchSelect/BuoyGate)가 낸 **한 표**뿐 — 판단은 여기서
ch.Decomposition = 'PARALLEL_AND';
ins = {'at_end','hold_ok','loop_ok','dock_ok','dtask','nav_ok', ...
       'k_obs','vote','near','is_lo','fb','tk','nv_b','fb_b','nv_s'};
for k = 1:numel(ins)
    d = Stateflow.Data(ch);  d.Name = ins{k};  d.Scope = 'Input';  d.Port = k;
end
outs = {'task','mode','bay_k','bay_lock','tdir','s_lock'};
for k = 1:numel(outs)
    d = Stateflow.Data(ch);  d.Name = outs{k};  d.Scope = 'Output';  d.Port = k;
    d.DataType = 'double';
end
for nm = {'bn','bkp','sn','skp','tcur'}
    d = Stateflow.Data(ch);  d.Name = nm{1};  d.Scope = 'Local';  d.DataType = 'double';  d.Props.InitialValue = '0';
end
R1 = Stateflow.State(ch);  R1.LabelString = 'Mission';   R1.Position = [10 10 1420 700];   R1.ExecutionOrder = 1;
R2 = Stateflow.State(ch);  R2.LabelString = 'BayPick';   R2.Position = [10 740 960 370];   R2.ExecutionOrder = 2;
R3 = Stateflow.State(ch);  R3.LabelString = 'TurnPick';  R3.Position = [10 1140 1060 430];  R3.ExecutionOrder = 3;

%  상태 열다섯 — Start(0) 다음에 구간표의 열네 줄. 뱀 모양으로 놓는다 (한 줄에 다섯)
nS = numel(names) + 1;
st = cell(1, nS);
W = 190;  H = 70;  GX = 90;  GY = 110;
for k = 1:nS
    row = floor((k-1)/5);  col = mod(k-1, 5);
    if mod(row, 2) == 1, col = 4 - col; end
    s = Stateflow.State(R1);
    if k == 1
        s.LabelString = sprintf('Start\nen: task = 0; mode = 0;');
    else
        s.LabelString = sprintf('%s\nen: task = %d; mode = %d;', names{k-1}, k-1, tt(k-1,1));
    end
    s.Position = [40 + col*(W+GX), 60 + row*(H+GY), W, H];
    st{k} = s;
end
t0 = Stateflow.Transition(R1);
t0.Destination = st{1};  t0.DestinationOClock = 0;
p = st{1}.Position;  t0.SourceEndPoint = [p(1)+p(3)/2, p(2)-30];  t0.MidPoint = [p(1)+p(3)/2, p(2)-15];

%  전이 조건 — 그 구간의 유도가 낸 완료 깃발. dtask 가 같은지까지 본다:
%  깃발은 한 스텝 늦은 task 로 계산되므로, 이웃 구간의 깃발을 잘못 받지 않게 한다
flag_of = {'at_end','hold_ok','loop_ok','hold_ok','dock_ok'};   % mode 1..5 -> 깃발 (5 는 LOS)
for k = 1:nS-1
    a = st{k};  b = st{k+1};
    tr = Stateflow.Transition(R1);  tr.Source = a;  tr.Destination = b;
    if k == 1
        tr.LabelString = '[nav_ok > 0.5]';
    else
        md = tt(k-1,1);
        switch md
            case {1,5}, f = 'at_end';
            case 2,     f = 'loop_ok';
            case 3,     f = 'hold_ok';
            case 4,     f = 'dock_ok';
        end
        tr.LabelString = sprintf('[%s > 0.5 && dtask == %d]', f, k-1);
    end
    pa = a.Position;  pb = b.Position;
    if abs(pa(2) - pb(2)) < 1                    % 같은 줄
        if pb(1) > pa(1), tr.SourceOClock = 3; tr.DestinationOClock = 9;
        else,             tr.SourceOClock = 9; tr.DestinationOClock = 3; end
    else                                         % 다음 줄로 내려감
        tr.SourceOClock = 6;  tr.DestinationOClock = 0;
    end
end
clear flag_of

%  BayPick — 3-3 절 "베이 선택 판단 (Stateflow)". k_obs = PlcRay 가 이번 스텝에 본 베이 (못 보면 0)
%    Wait -> Look (WP1 유지부터 — 북향이라 세 베이가 다 화각 안) -> Locked (같은 베이 nv_b 번 연속)
%                                                              -> Fallback (도킹 구간에 들도록 못 정함)
W = 230;  H = 110;  ox = 10;  oy = 750;
mk = @(lbl, x, y) local_state(R2, lbl, [ox+x oy+y W H]);
sW = mk(sprintf('Wait\nen: bay_k = fb_b; bay_lock = 0;'), 40, 60);
sL = mk(sprintf(['Look\nen: bn = 0; bkp = 0;\n' ...
                 'du: if k_obs > 0, if k_obs == bkp, bn = bn + 1; else, bkp = k_obs; bn = 1; end, end']), 360, 60);
sK = mk(sprintf('Locked\nen: bay_k = bkp; bay_lock = 1;'), 680, 20);
sF = mk(sprintf('Fallback\nen: bay_k = fb_b; bay_lock = 2;'), 680, 200);
t0 = Stateflow.Transition(R2);  t0.Destination = sW;  t0.DestinationOClock = 0;
p = sW.Position;  t0.SourceEndPoint = [p(1)+p(3)/2, p(2)-30];  t0.MidPoint = [p(1)+p(3)/2, p(2)-15];
local_tr(R2, sW, sL, '[dtask >= 2]', 3, 9);
local_tr(R2, sL, sK, '[bn >= nv_b]', 2, 9);
local_tr(R2, sL, sF, '[dtask >= 4]', 4, 9);

%  TurnPick — 3-4 절 선회 방향. vote = BuoyGate 가 이 구간 부표로 확인한 한 표 (+1 · −1, 아니면 0)
%    Idle -> Look (선회 구간마다 새로) -> Locked (같은 방향 nv_s 번 연속) / Fallback (원 가까이까지 못 정함 — 표 부호)
W = 250;  ox = 10;  oy = 1150;
mk = @(lbl, x, y) local_state(R3, lbl, [ox+x oy+y W H]);
sI = mk(sprintf('Idle\nen: tdir = 0; s_lock = 0;'), 40, 140);
sL = mk(sprintf(['Look\nen: sn = 0; skp = 0; tdir = 0; s_lock = 0; tcur = tk;\n' ...
                 'du: if vote ~= 0, if vote == skp, sn = sn + 1; else, skp = vote; sn = 1; end, end']), 400, 140);
sK = mk(sprintf('Locked\nen: tdir = skp; s_lock = 1;'), 760, 40);
sF = mk(sprintf('Fallback\nen: tdir = fb; s_lock = 2;'), 760, 260);
t0 = Stateflow.Transition(R3);  t0.Destination = sI;  t0.DestinationOClock = 0;
p = sI.Position;  t0.SourceEndPoint = [p(1)+p(3)/2, p(2)-30];  t0.MidPoint = [p(1)+p(3)/2, p(2)-15];
local_tr(R3, sI, sL, '[is_lo > 0.5]', 3, 9);
local_tr(R3, sL, sI, '[is_lo < 0.5]', 7, 5);
local_tr(R3, sL, sL, '[tk ~= tcur]', 12, 11);              % 선회 구간이 바로 다음 선회 구간으로 — 새로 셈
local_tr(R3, sL, sK, '[sn >= nv_s]', 2, 9);
local_tr(R3, sL, sF, '[near > 0.5]', 4, 9);
local_tr(R3, sK, sL, '[is_lo > 0.5 && tk ~= tcur]', 8, 1);
local_tr(R3, sF, sL, '[is_lo > 0.5 && tk ~= tcur]', 10, 5);
local_tr(R3, sK, sI, '[is_lo < 0.5]', 9, 1);
local_tr(R3, sF, sI, '[is_lo < 0.5]', 8, 6);

%  상태기계가 낸 task · mode 는 한 스텝 늦춰 유도부와 모드 선택으로 간다 (대수 루프 차단)
add_block('simulink/Discrete/Unit Delay', [ss '/TaskDly'], 'InitialCondition','0', ...
          'SampleTime','Ts_ctrl', 'Position', [700 80 740 110]);
add_block('simulink/Discrete/Unit Delay', [ss '/ModeDly'], 'InitialCondition','0', ...
          'SampleTime','Ts_ctrl', 'Position', [700 160 740 190]);
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/ModeSwitch'], ...
          'Position', [850 60 1060 560]);
sl_fcn(ss, 'ModeSwitch', modeCode());
add_block('simulink/Sources/Constant', [ss '/TT'], 'Value','task_tab', ...
          'Position', [700 260 790 285]);

L = @(a,b) add_line(ss, a, b, 'autorouting','on');
L('flags/1','DmxFlags/1');
for k = 1:4, L(sprintf('DmxFlags/%d',k), sprintf('MissionFSM/%d',k)); end
L('TaskDly/1','MissionFSM/5');   L('nav_ok/1','MissionFSM/6');
L('MissionFSM/1','TaskDly/1');   L('MissionFSM/2','ModeDly/1');
%  ModeSwitch(mode, task, tt, psi_los, psi_lo, href, dref, psi_oa, u_oa, oa, x, y, psi)
L('ModeDly/1','ModeSwitch/1');  L('TaskDly/1','ModeSwitch/2');  L('TT/1','ModeSwitch/3');
src = {'psi_los','psi_lo','href','dref','psi_oa','u_oa','oa','x_n','y_n','psi','r_lo','cam_b','cam_ok'};
for k = 1:numel(src), L([src{k} '/1'], sprintf('ModeSwitch/%d', k+3)); end
add_block('simulink/Sources/Constant', [ss '/CamTasks'], 'Value','cam_tasks',    'Position', [700 330 790 355]);
add_block('simulink/Sources/Constant', [ss '/CamMax'],   'Value','[cam_gate_max cam_w cam_tau Ts_ctrl]', 'Position', [700 380 790 405]);
L('CamTasks/1', sprintf('ModeSwitch/%d', numel(src)+4));
L('CamMax/1',   sprintf('ModeSwitch/%d', numel(src)+5));
o = {'psi_ref','u_ref','x_ref','y_ref','gate_p','gate_u','r_ref','cam_used'};
for k = 1:numel(o), L(sprintf('ModeSwitch/%d',k), [o{k} '/1']); end
L('MissionFSM/1','task/1');  L('MissionFSM/2','mode/1');  L('TaskDly/1','task_d/1');
%  BayPick · TurnPick 입력 — 한 표 여섯과 상수 셋
sel = {'plc_k','s_vote','s_near','s_islo','s_fb','s_tk'};
for k = 1:numel(sel), L([sel{k} '/1'], sprintf('MissionFSM/%d', 6+k)); end
cv = {'NvB','bay_prm(4)'; 'FbB','bay_prm(5)'; 'NvS','search_prm(4)'};
for k = 1:3
    add_block('simulink/Sources/Constant', [ss '/' cv{k,1}], 'Value', cv{k,2}, 'Position', [250 300+50*k 330 325+50*k]);
    L([cv{k,1} '/1'], sprintf('MissionFSM/%d', 12+k));
end
%  베이 번호 · 선회 방향도 한 스텝 늦춰 유도로 — 유도의 완료 깃발이 다시 이 차트로 들어오므로 (대수 루프 차단)
dl = {'BayDly','bay_k','bay_prm(5)', 3; 'TdirDly','tdir','0', 5};
for k = 1:2
    add_block('simulink/Discrete/Unit Delay', [ss '/' dl{k,1}], 'InitialCondition', dl{k,3}, ...
              'SampleTime','Ts_ctrl', 'Position', [700 440+60*k 740 470+60*k]);
    L(sprintf('MissionFSM/%d', dl{k,4}), [dl{k,1} '/1']);  L([dl{k,1} '/1'], [dl{k,2} '/1']);
end
L('MissionFSM/4','bay_lock/1');  L('MissionFSM/6','s_lock/1');
Simulink.BlockDiagram.arrangeSystem(ss);
sl_note(ss, 'n_m', ['Stateflow 차트 하나가 전 구간을 돌린다 (C1). 병렬 영역 셋 — Mission · BayPick · TurnPick' newline ...
    'Mission : 상태 = 구간표 task_tab 의 한 줄' newline ...
    'Start -> Gates -> WP1_Hold -> ToDock -> Dock -> DockOut -> ToRed -> Search_Red ->' newline ...
    'Search_Green -> Search_Yellow -> ToWP2 -> WP2_Hold -> Obstacle -> ExitGate -> Finish' newline ...
    'BayPick : 지정 표식이 가리킨 베이를 확정 (3-3)     TurnPick : 부표 색이 정한 선회 방향을 확정 (3-4)' newline ...
    'ModeSwitch — mode 로 선수각·속도·위치 지령의 출처를 고른다. 판단은 차트 한 곳에만 있다'], 80, 700);
end

function c = modeCode()
c = strjoin({
'function [psi_ref, u_ref, x_ref, y_ref, gate_p, gate_u, r_ref, cam_used] = ModeSwitch( ...'
'         mode, task, tt, psi_los, psi_lo, href, dref, psi_oa, u_oa, oa, x, y, psi, r_lo, ...'
'         cam_b, cam_ok, cam_tasks, cam_max)'
'%#codegen'
'%  mode 0 대기      선수각 그대로, 추력 0'
'%  mode 1 LOS       LOS 선수각 + 구간 속력 (gate_u). 게이트 구간은 카메라 방위가 있으면 그것'
'%  mode 2 선회      벡터필드 선수각 + 구간 속력'
'%  mode 3 위치유지  위치제어가 전후·횡 속도를 냄 (gate_p) — 유지점과 그 선수각'
'%  mode 4 접안      위치제어 — 접안 3단계 기준점'
'%  mode 5 LOS+회피  회피기가 막혔다(oa) 하면 회피 방위각과 회피 속력, 아니면 LOS'
'%  gate_u 와 gate_p 는 동시에 1 이 되지 않는다 — OuterLoop 이 둘을 더해 모드를 가른다'
'%  게이트 구간(cam_tasks) — 카메라가 본 적·녹 쌍 중심 방위로 LOS 선수각을 고침 (요구조건 3-1)'
'%    psi_cam = psi + cam_b   (cam_b 선수 기준, 우현 + = NED 시계 + 와 같은 방향)'
'%    psi_ref = psi_los + dc,  dc 는 cam_w*(psi_cam - psi_los) 를 시상수 cam_tau 로 따라감 (쌍이 안 보이면 0 으로)'
'%    cam_max = [버림 각, cam_w, cam_tau, Ts]. 예전에는 쌍이 보이면 psi_cam 으로 통째로 바꿔 탔음 —'
'%    VRX 에서 쌍이 0.5 s 단위로 깜박여 지령이 ±20° 튀고 5 번 게이트를 넘쳐 가 선미가 초록 부표 0.04 m 까지 (2026-12-15)'
'%    지도 LOS 선수각과 cam_max 넘게 다르면 다른 물체를 쌍으로 본 것 — 버리고 LOS'
'%    쌍이 안 보이면 (게이트에 바짝 붙어 부표가 화면 밖으로 나간 순간 등) LOS 로 이어감'
'persistent dc'
'if isempty(dc), dc = 0; end'
'psi_ref = psi;  u_ref = 0;  x_ref = x;  y_ref = y;  gate_p = 0;  gate_u = 0;  r_ref = 0;  cam_used = 0;'
't = round(task);  ur = 0;'
'if t >= 1 && t <= size(tt,1), ur = tt(t,2); end'
'md = round(mode);'
'if md == 1'
'    psi_ref = psi_los;  u_ref = ur;  gate_u = 1;'
'    dt = 0;'
'    if any(t == cam_tasks)'
'        if cam_ok > 0.5'
'            pc = psi + cam_b;  pc = atan2(sin(pc), cos(pc));'
'            d = pc - psi_los;  d = atan2(sin(d), cos(d));'
'            if abs(d) < cam_max(1), dt = cam_max(2)*d;  cam_used = 1; end'
'        end'
'        dc = dc + cam_max(4)/(cam_max(3) + cam_max(4))*(dt - dc);'
'        psi_ref = atan2(sin(psi_los + dc), cos(psi_los + dc));'
'    else'
'        dc = 0;'
'    end'
'elseif md == 2'
'    psi_ref = psi_lo;   u_ref = ur;  gate_u = 1;  r_ref = r_lo;'
'elseif md == 3'
'    x_ref = href(1);  y_ref = href(2);  psi_ref = href(3);  gate_p = 1;'
'elseif md == 4'
'    x_ref = dref(1);  y_ref = dref(2);  psi_ref = dref(3);  gate_p = 1;'
'elseif md == 5'
'    gate_u = 1;'
'    if oa > 0.5'
'        psi_ref = psi_oa;  u_ref = min(ur, max(u_oa, 0.3));'
'    else'
'        psi_ref = psi_los;  u_ref = ur;'
'    end'
'end'
}, newline);
end

% =====================================================================
% 3단 · OUTER LOOP — W08 실습 E 와 같다. u_ref 만 상수가 아니라 구간표에서 온다
% =====================================================================
function addOuterLoop(m, xy)
ss = add_subsys(m, 'OuterLoop', [xy(1) xy(2) xy(1)+200 xy(2)+400], ...
        {'x_ref','y_ref','x_n','y_n','psi','gate_p','gate_u','u_ref'}, {'u_cmd','v_cmd'}, ...
        gnc_colour('control'));
add_sum(ss, 'ErrN', '|+-', [250  90]);
add_sum(ss, 'ErrE', '|+-', [250 250]);
add_line(ss, 'x_ref/1','ErrN/1');  add_line(ss, 'x_n/1','ErrN/2');
add_line(ss, 'y_ref/1','ErrE/1');  add_line(ss, 'y_n/1','ErrE/2');
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Rotate'], 'Position', [350 60 500 300]);
sl_fcn(ss, 'Rotate', strjoin({
  'function [e_x, e_y] = Rotate(e_N, e_E, psi)'
  '%#codegen'
  '%  NED 위치 오차 -> 선체고정 오차. e_x 앞, e_y 우현 [m]'
  'e_x =  cos(psi)*e_N + sin(psi)*e_E;'
  'e_y = -sin(psi)*e_N + cos(psi)*e_E;'}, newline));
add_line(ss,'ErrN/1','Rotate/1');  add_line(ss,'ErrE/1','Rotate/2');  add_line(ss,'psi/1','Rotate/3');
sl_gain(ss, 'Kp_x', 'Kp_x', 560,  80);   sl_gain(ss, 'Kp_y', 'Kp_y', 560, 220);
sl_sat(ss, 'SatU', 'u_max', 660,  80);   sl_sat(ss, 'SatV', 'v_max', 660, 220);
add_block('simulink/Math Operations/Product', [ss '/GateU'],   'Position', [780  70 810 110]);
add_block('simulink/Math Operations/Product', [ss '/GateV'],   'Position', [780 210 810 250]);
add_block('simulink/Math Operations/Product', [ss '/GateFwd'], 'Position', [780 410 810 450]);
add_line(ss,'Rotate/1','Kp_x/1');  add_line(ss,'Kp_x/1','SatU/1');
add_line(ss,'Rotate/2','Kp_y/1');  add_line(ss,'Kp_y/1','SatV/1');
add_line(ss,'SatU/1','GateU/1');   add_line(ss,'gate_p/1','GateU/2', 'autorouting','on');
add_line(ss,'SatV/1','GateV/1');   add_line(ss,'gate_p/1','GateV/2', 'autorouting','on');
add_line(ss,'u_ref/1','GateFwd/1', 'autorouting','on');  add_line(ss,'gate_u/1','GateFwd/2', 'autorouting','on');
add_sum(ss, 'SumCmd', '++', [900 90]);
add_line(ss,'GateU/1','SumCmd/1');  add_line(ss,'GateFwd/1','SumCmd/2', 'autorouting','on');
add_line(ss,'SumCmd/1','u_cmd/1', 'autorouting','on');  add_line(ss,'GateV/1','v_cmd/1', 'autorouting','on');
Simulink.BlockDiagram.arrangeSystem(ss);
end

% =====================================================================
% 4단 · INNER LOOP — W08 실습 E 와 같다 (속도 PI 둘 + 선수각 P–D + 3 추진기 배분)
% =====================================================================
function addInnerLoop(m, xy)
ss = add_subsys(m, 'InnerLoop', [xy(1) xy(2) xy(1)+200 xy(2)+400], ...
        {'u_cmd','u','v_cmd','v','psi_ref','psi','r','gate_p','r_ref'}, {'FL_cmd','FR_cmd','FB_cmd'}, ...
        gnc_colour('control'));
add_sum(ss, 'SumU', '|+-', [250  90]);
add_sum(ss, 'SumV', '|+-', [250 210]);
add_line(ss,'u_cmd/1','SumU/1');  add_line(ss,'u/1','SumU/2');
add_line(ss,'v_cmd/1','SumV/1');  add_line(ss,'v/1','SumV/2');
add_block('simulink/Math Operations/Product', [ss '/GateSway'], 'Position', [300 190 330 230]);
add_line(ss,'SumV/1','GateSway/1');  add_line(ss,'gate_p/1','GateSway/2', 'autorouting','on');
sl_pi(ss, 'PI_u', 'Kp_u', 'Ki_u', '2*F_max',   420,  60, 'Kb');
sl_pi(ss, 'PI_v', 'Kp_v', 'Ki_v', 'F_bow_max', 420, 180, 'Kb');
add_line(ss,'SumU/1','PI_u/1');  add_line(ss,'GateSway/1','PI_v/1');
add_ssa(ss, 'ErrPsi', 'Ssa', [250 330], 70);
add_line(ss,'psi_ref/1','ErrPsi/1');  add_line(ss,'psi/1','ErrPsi/2');
%  선수각 P + 요레이트 D (r_ref - r) + 요레이트 피드포워드 Nr*r_ref.
%  W08 은 D 를 -Kd*r 로 두었다 — 곧게 갈 때는 같지만, 돌 때는 Nr*r 를 P 혼자 메워야 해서
%  정상오차가 남는다 (반경 5 m · 0.8 m/s 에서 400 게인으로 18°)
sl_gain(ss, 'Kp_psi',  'Kp_psi', 450, 310);
add_sum(ss, 'ErrR', '|+-', [380 440]);
add_line(ss,'r_ref/1','ErrR/1', 'autorouting','on');  add_line(ss,'r/1','ErrR/2', 'autorouting','on');
sl_gain(ss, 'Kd_rate', 'Kd_psi', 450, 440);
sl_gain(ss, 'Kff_r', 'r_ff_on*Nr', 450, 520);
add_line(ss,'Ssa/1','Kp_psi/1');  add_line(ss,'ErrR/1','Kd_rate/1');
add_line(ss,'r_ref/1','Kff_r/1', 'autorouting','on');
add_sum(ss, 'SumN', '|+++', [580 330]);
add_line(ss,'Kp_psi/1','SumN/1');  add_line(ss,'Kd_rate/1','SumN/2', 'autorouting','on');
add_line(ss,'Kff_r/1','SumN/3', 'autorouting','on');
sl_sat(ss, 'SatN', '2*F_max*half_beam + F_bow_max*l_bow', 650, 310);
add_line(ss,'SumN/1','SatN/1');
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/Alloc'], 'Position', [830 60 1010 460]);
sl_fcn(ss, 'Alloc', allocCode());
add_line(ss,'PI_u/1','Alloc/1');
sl_gain(ss, 'BowOn', 'bow_on', 700, 180);
add_line(ss,'PI_v/1','BowOn/1');  add_line(ss,'BowOn/1','Alloc/2');  add_line(ss,'SatN/1','Alloc/3');
sl_const(ss, 'PRM', 'alloc_prm', 640, 425);
add_line(ss,'PRM/1','Alloc/4');
o = {'FL_cmd','FR_cmd','FB_cmd'};
for k = 1:3, add_line(ss, sprintf('Alloc/%d',k), [o{k} '/1'], 'autorouting','on'); end
Simulink.BlockDiagram.arrangeSystem(ss);
end

function src = allocCode()
src = strjoin({
  'function [FL, FR, FB] = Alloc(X, Y, N, p)'
  '%#codegen'
  '%  추력 배분 (W06 · W08) — X = FL + FR,  Y = FB,  N = (FL - FR)*b + l3*FB'
  '%  선수추진기가 횡력을 내면 딸려 오는 요 모멘트 l3*FB 를 좌·우가 되받는다'
  'b = p(1);  l3 = p(2);  Fmax = p(3);  Fbmax = p(4);'
  'FB = min(max(Y, -Fbmax), Fbmax);'
  'M  = N - l3*FB;'
  'FL = min(max(X/2 + M/(2*b), -Fmax), Fmax);'
  'FR = min(max(X/2 - M/(2*b), -Fmax), Fmax);'
  }, newline);
end

% =====================================================================
% 5단 · THRUSTERS — W08 실습 E 와 같다 (역프로펠러 -> 모터 1차 지연 -> 프로펠러)
% =====================================================================
function addThrusters(m, xy)
ss = add_subsys(m, 'Thrusters', [xy(1) xy(2) xy(1)+170 xy(2)+200], ...
        {'FL_cmd','FR_cmd','FB_cmd'}, {'FL','FR','FB'}, gnc_colour('thruster'));
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/F2n'], 'Position', [170 70 320 318]);
sl_fcn(ss, 'F2n', strjoin({
  'function n_cmd = F2n(FL, FR, FB, k, lim)'
  '%#codegen'
  '%  역프로펠러 법칙 F = k n|n|  ->  n = sign(F) sqrt(|F|/k). 채널별 회전수 상한'
  'F = [FL; FR; FB];  n_cmd = zeros(3,1);'
  'for i = 1:3'
  '    ni = sign(F(i)) * sqrt(abs(F(i))/k);'
  '    n_cmd(i) = min(max(ni, -lim(i)), lim(i));'
  'end'}, newline));
add_block('simulink/Sources/Constant', [ss '/Kp'], 'Position',[40 320 130 350], 'Value','k_prop');
add_block('simulink/Sources/Constant', [ss '/Nm'], 'Position',[40 370 130 400], 'Value','[n_max; n_max; n_bow_max]');
add_block('simulink/Sources/Constant', [ss '/Kp_n'], 'Position',[430 320 520 350], 'Value','k_prop');
add_block('simulink/Continuous/State-Space', [ss '/MotorLag'], 'Position',[380 85 500 145]);
set_param([ss '/MotorLag'], 'A','-eye(3)/tau_n', 'B','eye(3)/tau_n', 'C','eye(3)', 'D','zeros(3)', 'X0','zeros(3,1)');
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/n2F'], 'Position', [560 70 700 190]);
sl_fcn(ss, 'n2F', strjoin({
  'function [FL, FR, FB] = n2F(n, k)'
  '%#codegen'
  'FL = k*n(1)*abs(n(1));  FR = k*n(2)*abs(n(2));  FB = k*n(3)*abs(n(3));'}, newline));
in = {'FL_cmd','FR_cmd','FB_cmd'};  out = {'FL','FR','FB'};
for k = 1:3, add_line(ss, [in{k} '/1'], sprintf('F2n/%d',k), 'autorouting','on'); end
add_line(ss,'Kp/1','F2n/4','autorouting','on');  add_line(ss,'Nm/1','F2n/5','autorouting','on');
add_line(ss,'F2n/1','MotorLag/1','autorouting','on');  add_line(ss,'MotorLag/1','n2F/1','autorouting','on');
add_line(ss,'Kp_n/1','n2F/2','autorouting','on');
for k = 1:3, add_line(ss, sprintf('n2F/%d',k), [out{k} '/1'], 'autorouting','on'); end
Simulink.BlockDiagram.arrangeSystem(ss);
end

% =====================================================================
% 6단 · MOTION MODEL (오프라인) — W08 실습 E 와 같다
% =====================================================================
function addMotionModel(m, xy)
ss = add_subsys(m, 'MotionModel', [xy(1) xy(2) xy(1)+210 xy(2)+400], ...
        {'FL','FR','FB'}, {'x_n','y_n','psi','u','v','r','beta'}, gnc_colour('plant'));
add_block('simulink/Sources/Constant', [ss '/p'], 'Position', [40 420 130 450], ...
          'Value', '[m_usv; Izz; Xu; Xuu; Yv; Yvv; Nr; Nrr; half_beam; l_bow]');
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/EOM'], 'Position', [280 140 460 600]);
sl_fcn(ss, 'EOM', strjoin({
  'function xdot = EOM(s, FL, FR, FB, p)'
  '%#codegen'
  '%  3 자유도 WAM-V 운동방정식 (NED). 계수는 VRX 플러그인 값'
  'u = s(1); v = s(2); r = s(3); psi = s(6);'
  'm = p(1); Izz = p(2); Xu = p(3); Xuu = p(4); Yv = p(5); Yvv = p(6);'
  'Nr = p(7); Nrr = p(8); b_half = p(9); l3 = p(10);'
  'X = FL + FR;  Y = FB;  N = (FL - FR)*b_half + l3*FB;'
  'du = (X - (Xu + Xuu*abs(u))*u)/m + v*r;'
  'dv = (Y - (Yv + Yvv*abs(v))*v)/m - u*r;'
  'dr = (N - (Nr + Nrr*abs(r))*r)/Izz;'
  'xdot = [du; dv; dr; u*cos(psi) - v*sin(psi); u*sin(psi) + v*cos(psi); r];'}, newline));
add_block('simulink/Continuous/Integrator', [ss '/Integ'], 'Position', [560 325 590 355], 'InitialCondition','x0');
add_block('simulink/User-Defined Functions/MATLAB Function', [ss '/States'], 'Position', [680 100 840 640]);
sl_fcn(ss, 'States', strjoin({
  'function [x_n, y_n, psi, u, v, r, beta] = States(s)'
  '%#codegen'
  'u = s(1); v = s(2); r = s(3); x_n = s(4); y_n = s(5);'
  'psi = atan2(sin(s(6)), cos(s(6)));'
  'beta = atan2(v, u);'}, newline));
add_line(ss,'EOM/1','Integ/1');  add_line(ss,'Integ/1','States/1');
add_line(ss,'Integ/1','EOM/1','autorouting','on');
add_line(ss,'FL/1','EOM/2','autorouting','on');  add_line(ss,'FR/1','EOM/3','autorouting','on');
add_line(ss,'FB/1','EOM/4','autorouting','on');  add_line(ss,'p/1','EOM/5','autorouting','on');
o = {'x_n','y_n','psi','u','v','r','beta'};
for k = 1:7, add_line(ss, sprintf('States/%d',k), [o{k} '/1'], 'autorouting','on'); end
end

% =====================================================================
% VRX 쪽 — 항법 · 회피 이음새 · 목표점 · 모드 발행
% =====================================================================
function c = navCode()
c = strjoin({
'function [x_n, y_n, psi, u, v, r, beta, nav_ok] = Nav(ex, ey, qx, qy, qz, qw, bx, by, wz, org_x, org_y)'
'%#codegen'
'%  ENU(동 x · 북 y · 선체 y 좌현) -> NED(북 x · 동 y · 선체 y 우현).'
'%  첫 메시지 전에는 Subscribe 가 0 버스를 낸다 — nav_ok 0 으로 미션을 붙잡아 둔다'
'if ex == 0 && ey == 0'
'    x_n = 0; y_n = 0; psi = 0; u = 0; v = 0; r = 0; beta = 0; nav_ok = 0;'
'    return'
'end'
'x_n = ey - org_x;'
'y_n = ex - org_y;'
'yaw_enu = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz));'
'p   = pi/2 - yaw_enu;'
'psi = atan2(sin(p), cos(p));'
'u = bx;  v = -by;  r = -wz;'
'beta = atan2(v, u);'
'nav_ok = 1;'}, newline);
end

function addAvoidSeam(m, xy)
% W09 이음새 — 파이썬 회피기는 **지령**(방위각 · 속력 · 막힘)만 낸다. 제어는 여기서 (C2)
s = add_subsys(m, 'AvoidSeam', [xy(1) xy(2) xy(1)+170 xy(2)+120], {}, {'psi_oa','u_oa','oa'}, ...
               gnc_colour('guidance'));
add_block('ros2lib/Subscribe', [s '/CmdSub'], 'Position',[80 50 210 170]);
set_param([s '/CmdSub'], 'topicSource','Specify your own', 'topic','/vfh/command', ...
          'messageType','geometry_msgs/Twist', 'sampleTime','Ts_ctrl', 'QOSDepth','1');
add_block('simulink/Signal Routing/Bus Selector', [s '/SelCmd'], 'Position',[300 100 350 160]);
set_param([s '/SelCmd'], 'OutputSignals','linear.x,angular.z');
add_block('ros2lib/Subscribe', [s '/FlagSub'], 'Position',[80 300 210 360]);
set_param([s '/FlagSub'], 'topicSource','Specify your own', 'topic','/vfh/oa_flag', ...
          'messageType','std_msgs/Bool', 'sampleTime','Ts_ctrl', 'QOSDepth','1');
add_block('simulink/Signal Routing/Bus Selector', [s '/SelFlag'], 'Position',[300 320 350 360]);
set_param([s '/SelFlag'], 'OutputSignals','data');
add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToD'], ...
          'OutDataTypeStr','double', 'Position',[400 325 450 355]);
add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToDn'], ...
          'OutDataTypeStr','double', 'Position',[300 40 350 70]);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Seam'], 'Position',[560 60 740 360]);
sl_fcn(s, 'Seam', strjoin({
  'function [psi_oa, u_oa, oa] = Seam(isnew, ux, az, flag, Ts, tout)'
  '%#codegen'
  '%  파이썬은 ENU 로 말한다 (0 = 동, 반시계 +). 제어는 NED (0 = 북, 시계 +)'
  '%  oa = 막혔다(flag) AND 명령이 아직 살아 있다(끊긴 지 tout 초 미만)'
  'persistent age'
  'if isempty(age), age = 1e3; end'
  'if isnew > 0.5, age = 0; else, age = age + Ts; end'
  'p = pi/2 - az;'
  'psi_oa = atan2(sin(p), cos(p));'
  'u_oa = ux;'
  'oa = double(flag > 0.5 && age < tout);'}, newline));
add_block('simulink/Sources/Constant', [s '/Ts'],  'Value','Ts_ctrl',    'Position',[400 400 470 425]);
add_block('simulink/Sources/Constant', [s '/TO'],  'Value','oa_timeout', 'Position',[400 450 470 475]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('CmdSub/1','ToDn/1');  L('ToDn/1','Seam/1');
L('CmdSub/2','SelCmd/1');  L('SelCmd/1','Seam/2');  L('SelCmd/2','Seam/3');
L('FlagSub/2','SelFlag/1');  L('SelFlag/1','ToD/1');  L('ToD/1','Seam/4');
add_block('simulink/Sinks/Terminator', [s '/T_fn'], 'Position',[300 250 320 270]);
L('FlagSub/1','T_fn/1');
L('Ts/1','Seam/5');  L('TO/1','Seam/6');
L('Seam/1','psi_oa/1');  L('Seam/2','u_oa/1');  L('Seam/3','oa/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addGateSeam(m, xy)
% 게이트 카메라 이음새 — /tp/gate (geometry_msgs/Point: x 방위 rad 우현 +, y 쌍 보임, z 간격 px)
% 파이썬은 방위만 낸다. 그 방위로 돌리는 것은 ModeSwitch -> InnerLoop (C2)
addPointSeam(m, xy, 'GateSeam', '/tp/gate', {'cam_b','cam_ok'});
end

function addPointSeam(m, xy, name, topic, outs)
% 인지 노드 이음새 — geometry_msgs/Point (x 방위 rad 우현 +, y 보임 1/0) 를 [방위, 보임] 두 신호로
% 보임 = 노드가 찾았다(y) AND 메시지가 살아 있다(끊긴 지 cam_timeout 초 미만)
s = add_subsys(m, name, [xy(1) xy(2) xy(1)+170 xy(2)+100], {}, outs, gnc_colour('guidance'));
add_block('ros2lib/Subscribe', [s '/Sub'], 'Position',[80 50 210 170]);
set_param([s '/Sub'], 'topicSource','Specify your own', 'topic',topic, ...
          'messageType','geometry_msgs/Point', 'sampleTime','Ts_ctrl', 'QOSDepth','1');
add_block('simulink/Signal Routing/Bus Selector', [s '/Sel'], 'Position',[300 100 350 160]);
set_param([s '/Sel'], 'OutputSignals','x,y');
add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToDn'], ...
          'OutDataTypeStr','double', 'Position',[300 40 350 70]);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Seam'], 'Position',[480 40 660 220]);
sl_fcn(s, 'Seam', strjoin({
  'function [b_out, ok_out] = Seam(isnew, bx, seen, Ts, tout)'
  '%#codegen'
  'persistent age b ok'
  'if isempty(age), age = 1e3; b = 0; ok = 0; end'
  'if isnew > 0.5, age = 0; b = bx; ok = double(seen > 0.5); else, age = age + Ts; end'
  'b_out = b;'
  'ok_out = double(ok > 0.5 && age < tout);'}, newline));
add_block('simulink/Sources/Constant', [s '/Ts'], 'Value','Ts_ctrl',     'Position',[300 230 370 255]);
add_block('simulink/Sources/Constant', [s '/TO'], 'Value','cam_timeout', 'Position',[300 280 370 305]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('Sub/1','ToDn/1');  L('ToDn/1','Seam/1');
L('Sub/2','Sel/1');  L('Sel/1','Seam/2');  L('Sel/2','Seam/3');
L('Ts/1','Seam/4');  L('TO/1','Seam/5');
L('Seam/1',[outs{1} '/1']);  L('Seam/2',[outs{2} '/1']);
Simulink.BlockDiagram.arrangeSystem(s);
end

function addFakePlacard(m, xy)
% 오프라인 가짜 표식 카메라 — 지정 표식(월드 정답 plc_true)이 카메라 화각 · 거리 안이면 그 방위를 냄
% placard_detector.py 와 같은 꼴의 출력. 정답 자리는 여기와 판정만 앎 — 베이 선택은 이 방위만 보고 함
s = add_subsys(m, 'FakePlacard', [xy(1) xy(2) xy(1)+170 xy(2)+100], {'x_n','y_n','psi'}, {'plc_b','plc_ok'}, ...
               gnc_colour('measurement'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Cam'], 'Position',[300 40 480 220]);
sl_fcn(s, 'Cam', strjoin({
  'function [b, ok] = Cam(x, y, psi, q, p)'
  '%#codegen'
  '%  q = 표식 [북 동], p = cam_prm [카메라 앞 거리, 반화각, 최소, 최대 거리]'
  '%  표식은 뒷벽 앞 남쪽을 봄 — 카메라가 표식보다 2 m 넘게 남쪽에 있어야 보임'
  'cx = x + p(1)*cos(psi);  cy = y + p(1)*sin(psi);'
  'dn = q(1) - cx;  de = q(2) - cy;  d = sqrt(dn^2 + de^2);'
  'b = atan2(de, dn) - psi;  b = atan2(sin(b), cos(b));'
  'ok = double(abs(b) < p(2) && d > 3 && d < 35 && dn > 2);'
  'if ok < 0.5, b = 0; end'}, newline));
add_block('simulink/Sources/Constant', [s '/Q'],   'Value','plc_true', 'Position',[120 160 190 185]);
add_block('simulink/Sources/Constant', [s '/Prm'], 'Value','cam_prm',  'Position',[120 220 190 245]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('x_n/1','Cam/1');  L('y_n/1','Cam/2');  L('psi/1','Cam/3');  L('Q/1','Cam/4');  L('Prm/1','Cam/5');
L('Cam/1','plc_b/1');  L('Cam/2','plc_ok/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addBaySelect(m, xy)
% 베이 선택의 입력 — 3-3 절 "베이 선택 판단 (Stateflow)" 의 판단 입력
%   PlcRay  : 지정 표식 방위선을 표식 줄(북 bay_prm(1))까지 그어 동쪽 자리 -> 가장 가까운 베이 번호 (아니면 0)
%   판단 (Wait -> Look -> Locked / Fallback) 은 Mission/MissionFSM 의 BayPick 영역 — 차트는 하나 (C1)
s = add_subsys(m, 'BaySelect', [xy(1) xy(2) xy(1)+200 xy(2)+160], ...
               {'plc_b','plc_ok','x_n','y_n','psi'}, {'plc_k'}, gnc_colour('mission'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/PlcRay'], 'Position',[250 40 430 260]);
sl_fcn(s, 'PlcRay', strjoin({
  'function k = PlcRay(b, ok, x, y, psi, p, bays)'
  '%#codegen'
  '%  p = bay_prm [표식 북, 카메라 앞 거리, 허용 m, …]. 반환 k = 1 · 2 · 3 (못 맞추면 0)'
  'k = 0;'
  'if ok < 0.5, return; end'
  'cx = x + p(2)*cos(psi);  cy = y + p(2)*sin(psi);'
  'a = psi + b;  dn = p(1) - cx;'
  'if dn < 3 || cos(a) < 0.3, return; end          % 표식 줄과 거의 나란하면 동쪽 자리가 크게 흔들림'
  'e = cy + dn*tan(a);'
  '[dm, kk] = min(abs(bays(:)'' - e));'
  'if dm <= p(3), k = kk; end'}, newline));
add_block('simulink/Sources/Constant', [s '/P'],    'Value','bay_prm',       'Position',[100 300 170 325]);
add_block('simulink/Sources/Constant', [s '/BAYS'], 'Value','course.bays_e', 'Position',[100 350 170 375]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('plc_b/1','PlcRay/1');  L('plc_ok/1','PlcRay/2');  L('x_n/1','PlcRay/3');  L('y_n/1','PlcRay/4');
L('psi/1','PlcRay/5');  L('P/1','PlcRay/6');  L('BAYS/1','PlcRay/7');
L('PlcRay/1','plc_k/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function st = local_state(ch, lbl, pos)
st = Stateflow.State(ch);  st.LabelString = lbl;  st.Position = pos;
end

function local_tr(ch, a, b, lbl, so, do)
tr = Stateflow.Transition(ch);  tr.Source = a;  tr.Destination = b;  tr.LabelString = lbl;
tr.SourceOClock = so;  tr.DestinationOClock = do;
end

function addBuoySeam(m, xy)
% 탐색 부표 이음새 — /tp/buoy (x 방위 rad 우현 +, y 색 1 · 2 · 3, z 방향 +1 · −1)
s = add_subsys(m, 'BuoySeam', [xy(1) xy(2) xy(1)+170 xy(2)+120], {}, {'buoy_b','buoy_dir','buoy_ok'}, ...
               gnc_colour('guidance'));
add_block('ros2lib/Subscribe', [s '/Sub'], 'Position',[80 50 210 170]);
set_param([s '/Sub'], 'topicSource','Specify your own', 'topic','/tp/buoy', ...
          'messageType','geometry_msgs/Point', 'sampleTime','Ts_ctrl', 'QOSDepth','1');
add_block('simulink/Signal Routing/Bus Selector', [s '/Sel'], 'Position',[300 100 350 180]);
set_param([s '/Sel'], 'OutputSignals','x,y,z');
add_block('simulink/Signal Attributes/Data Type Conversion', [s '/ToDn'], ...
          'OutDataTypeStr','double', 'Position',[300 40 350 70]);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Seam'], 'Position',[480 40 660 240]);
sl_fcn(s, 'Seam', strjoin({
  'function [b_out, d_out, ok_out] = Seam(isnew, bx, col, dir, Ts, tout)'
  '%#codegen'
  'persistent age b d ok'
  'if isempty(age), age = 1e3; b = 0; d = 0; ok = 0; end'
  'if isnew > 0.5, age = 0; b = bx; d = dir; ok = double(col > 0.5); else, age = age + Ts; end'
  'b_out = b;  d_out = d;'
  'ok_out = double(ok > 0.5 && age < tout);'}, newline));
add_block('simulink/Sources/Constant', [s '/Ts'], 'Value','Ts_ctrl',     'Position',[300 230 370 255]);
add_block('simulink/Sources/Constant', [s '/TO'], 'Value','cam_timeout', 'Position',[300 280 370 305]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('Sub/1','ToDn/1');  L('ToDn/1','Seam/1');
L('Sub/2','Sel/1');  L('Sel/1','Seam/2');  L('Sel/2','Seam/3');  L('Sel/3','Seam/4');
L('Ts/1','Seam/5');  L('TO/1','Seam/6');
L('Seam/1','buoy_b/1');  L('Seam/2','buoy_dir/1');  L('Seam/3','buoy_ok/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addFakeBuoy(m, xy)
% 오프라인 가짜 부표 카메라 — 화각 안에서 **가장 가까운** 부표(= 화면에서 가장 큰 덩어리)의 방위 · 색 -> 규정 방향
s = add_subsys(m, 'FakeBuoy', [xy(1) xy(2) xy(1)+170 xy(2)+120], {'x_n','y_n','psi'}, ...
               {'buoy_b','buoy_dir','buoy_ok'}, gnc_colour('measurement'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Cam'], 'Position',[300 40 480 220]);
sl_fcn(s, 'Cam', strjoin({
  'function [b, dir, ok] = Cam(x, y, psi, B, p)'
  '%#codegen'
  '%  B = buoy_list [북 동 색], p = cam_prm [카메라 앞 거리, 반화각, …]. 규정 5.2(6): 빨강 · 초록 +1, 노랑 −1'
  'rule = [1 1 -1];'
  'cx = x + p(1)*cos(psi);  cy = y + p(1)*sin(psi);'
  'b = 0;  dir = 0;  ok = 0;  best = 40;'
  'for i = 1:size(B,1)'
  '    dn = B(i,1) - cx;  de = B(i,2) - cy;  d = sqrt(dn^2 + de^2);'
  '    a = atan2(de, dn) - psi;  a = atan2(sin(a), cos(a));'
  '    if abs(a) < p(2) && d > 1.5 && d < best'
  '        best = d;  b = a;  dir = rule(round(B(i,3)));  ok = 1;'
  '    end'
  'end'}, newline));
add_block('simulink/Sources/Constant', [s '/B'],   'Value','buoy_list', 'Position',[120 160 190 185]);
add_block('simulink/Sources/Constant', [s '/Prm'], 'Value','cam_prm',   'Position',[120 220 190 245]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('x_n/1','Cam/1');  L('y_n/1','Cam/2');  L('psi/1','Cam/3');  L('B/1','Cam/4');  L('Prm/1','Cam/5');
L('Cam/1','buoy_b/1');  L('Cam/2','buoy_dir/1');  L('Cam/3','buoy_ok/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addSearchSelect(m, xy)
% 탐색 선회 방향 — 학생이 만들 것 (3-4 절: 선회 궤적 생성 · 추종). see_search.py: "Stateflow 가 좌/우 한 비트를 받아서"
%   BuoyGate  : 카메라가 본 부표가 **이 구간의 부표**인가 (지도상 방위 허용 안 · 거리 안) -> 한 표 (+1 · −1, 아니면 0)
%   판단 (Idle -> Look -> Locked / Fallback) 은 Mission/MissionFSM 의 TurnPick 영역 — 차트는 하나 (C1)
s = add_subsys(m, 'SearchSelect', [xy(1) xy(2) xy(1)+200 xy(2)+180], ...
               {'buoy_b','buoy_dir','buoy_ok','x_n','y_n','psi','task_d'}, {'s_vote','s_near','s_islo','s_fb','s_tk'}, gnc_colour('mission'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/BuoyGate'], 'Position',[250 40 430 300]);
sl_fcn(s, 'BuoyGate', strjoin({
  'function [vote, near, is_lo, fb, tk] = BuoyGate(b, dir, ok, x, y, psi, task, tt, lt, p, cp)'
  '%#codegen'
  '%  p = search_prm [방위 허용, 최소 거리, 최대 거리, 연속 수, 근접배], cp(1) = 카메라 앞 거리'
  't = round(task);  vote = 0;  near = 0;  is_lo = 0;  fb = 1;  tk = t;'
  'if t < 1 || t > size(tt,1), return; end'
  'if tt(t,6) < 0.5, return; end'
  'is_lo = 1;  Lr = lt(tt(t,6), :);  fb = sign(Lr(4));'
  'near = double(sqrt((x - Lr(1))^2 + (y - Lr(2))^2) < p(5)*Lr(3));'
  'cx = x + cp(1)*cos(psi);  cy = y + cp(1)*sin(psi);'
  'be = atan2(Lr(2) - cy, Lr(1) - cx) - psi;'
  'd  = sqrt((Lr(1) - cx)^2 + (Lr(2) - cy)^2);'
  'e  = atan2(sin(b - be), cos(b - be));'
  'if ok > 0.5 && abs(dir) > 0.5 && abs(e) < p(1) && d > p(2) && d < p(3), vote = sign(dir); end'}, newline));
add_block('simulink/Sources/Constant', [s '/TT'], 'Value','task_tab',   'Position',[100 330 170 355]);
add_block('simulink/Sources/Constant', [s '/LT'], 'Value','loiter_tab', 'Position',[100 380 170 405]);
add_block('simulink/Sources/Constant', [s '/P'],  'Value','search_prm', 'Position',[100 430 170 455]);
add_block('simulink/Sources/Constant', [s '/CP'], 'Value','cam_prm',    'Position',[100 480 170 505]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('buoy_b/1','BuoyGate/1');  L('buoy_dir/1','BuoyGate/2');  L('buoy_ok/1','BuoyGate/3');
L('x_n/1','BuoyGate/4');  L('y_n/1','BuoyGate/5');  L('psi/1','BuoyGate/6');  L('task_d/1','BuoyGate/7');
L('TT/1','BuoyGate/8');  L('LT/1','BuoyGate/9');  L('P/1','BuoyGate/10');  L('CP/1','BuoyGate/11');
o = {'s_vote','s_near','s_islo','s_fb','s_tk'};
for k = 1:5, L(sprintf('BuoyGate/%d',k), [o{k} '/1']); end
Simulink.BlockDiagram.arrangeSystem(s);
end

function addFakeAvoid(m, xy)
% 오프라인 회피기 대역 — 가제보의 obstacle_avoider.py (라이다 격자 계획) 자리에 들어감
% 장애물 구간(mode 5)에서 obs_ref 점을 차례로 바라보는 방위를 psi_oa 로, oa = 1. 그 밖에서는 oa = 0
s = add_subsys(m, 'FakeAvoid', [xy(1) xy(2) xy(1)+170 xy(2)+100], {'x_n','y_n','task_d'}, ...
               {'psi_oa','u_oa','oa'}, gnc_colour('measurement'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Av'], 'Position',[300 40 480 220]);
sl_fcn(s, 'Av', strjoin({
  'function [psi_oa, u_oa, oa] = Av(x, y, task, tt, ref)'
  '%#codegen'
  'persistent k last'
  'if isempty(k), k = 1; last = -1; end'
  'psi_oa = 0;  u_oa = 1.0;  oa = 0;'
  't = round(task);'
  'if t < 1 || t > size(tt,1) || tt(t,1) ~= 5, last = t; return; end'
  'if t ~= last, k = 1; last = t; end'
  'while k < size(ref,1) && sqrt((ref(k,1) - x)^2 + (ref(k,2) - y)^2) < 2.5, k = k + 1; end'
  'psi_oa = atan2(ref(k,2) - y, ref(k,1) - x);  oa = 1;'}, newline));
add_block('simulink/Sources/Constant', [s '/TT'],  'Value','task_tab', 'Position',[120 160 190 185]);
add_block('simulink/Sources/Constant', [s '/Ref'], 'Value','obs_ref',  'Position',[120 220 190 245]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('x_n/1','Av/1');  L('y_n/1','Av/2');  L('task_d/1','Av/3');  L('TT/1','Av/4');  L('Ref/1','Av/5');
L('Av/1','psi_oa/1');  L('Av/2','u_oa/1');  L('Av/3','oa/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addFakeCam(m, xy)
% 오프라인 가짜 카메라 — gate_detector.py 와 같은 규칙으로 지도 위 부표의 "보이는" 쌍을 고름
s = add_subsys(m, 'FakeCam', [xy(1) xy(2) xy(1)+170 xy(2)+100], {'x_n','y_n','psi'}, {'cam_b','cam_ok'}, ...
               gnc_colour('measurement'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Cam'], 'Position',[300 40 480 220]);
sl_fcn(s, 'Cam', strjoin({
  'function [cam_b, cam_ok] = Cam(x, y, psi, red, grn, p)'
  '%#codegen'
  '%  p = [카메라 앞 거리, 반화각, 최소 거리, 최대 거리]. 부표 [북 동]'
  '%  보이는 것 — 화각 안 · 거리 안. 쌍 규칙 — 빨강이 오른쪽, 거리비 2 이하 (면적비 4 = 거리비 2)'
  '%  여럿이면 겉보기 크기(1/거리^2) 합이 가장 큰 쌍 = 가장 가까운 게이트'
  'cx = x + p(1)*cos(psi);  cy = y + p(1)*sin(psi);'
  'persistent n'
  'if isempty(n), n = 0; end'
  'n = n + 1;'
  'cam_b = 0;  cam_ok = 0;  best = 0;'
  'if numel(p) >= 5 && p(5) > 0.5 && mod(floor(n/10), 2) == 1, return; end   % 시험용 깜박임 (cam_flick) — 0.5 s 켜고 0.5 s 끔'
  'for i = 1:size(red,1)'
  '    [br, dr] = look(red(i,:), cx, cy, psi);'
  '    if abs(br) > p(2) || dr < p(3) || dr > p(4), continue; end'
  '    for j = 1:size(grn,1)'
  '        [bg, dg] = look(grn(j,:), cx, cy, psi);'
  '        if abs(bg) > p(2) || dg < p(3) || dg > p(4), continue; end'
  '        if br <= bg || max(dr,dg)/min(dr,dg) > 2, continue; end'
  '        sc = 1/dr^2 + 1/dg^2;'
  '        if sc > best, best = sc;  cam_b = 0.5*(br + bg);  cam_ok = 1; end'
  '    end'
  'end'
  'end'
  ''
  'function [b, d] = look(q, cx, cy, psi)'
  'dn = q(1) - cx;  de = q(2) - cy;'
  'b = atan2(de, dn) - psi;  b = atan2(sin(b), cos(b));'
  'd = sqrt(dn^2 + de^2);'
  'end'}, newline));
add_block('simulink/Sources/Constant', [s '/Red'], 'Value','cam_red', 'Position',[120 160 190 185]);
add_block('simulink/Sources/Constant', [s '/Grn'], 'Value','cam_grn', 'Position',[120 200 190 225]);
add_block('simulink/Sources/Constant', [s '/Prm'], 'Value','[cam_prm cam_flick]', 'Position',[120 240 190 265]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('x_n/1','Cam/1');  L('y_n/1','Cam/2');  L('psi/1','Cam/3');
L('Red/1','Cam/4');  L('Grn/1','Cam/5');  L('Prm/1','Cam/6');
L('Cam/1','cam_b/1');  L('Cam/2','cam_ok/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addRefModel(m, xy)
% 선수각 기준 모델 (Fossen 식 2 차) — psi_cmd 를 고른 psi_d · r_d 로
%   r_d' = wn^2 * ssa(psi_cmd - psi_d) + 2 zeta wn (r_cmd - r_d),   psi_d' = r_d,   |r_d| <= r_max
%   r_cmd — 선회(벡터필드)의 요레이트 피드포워드. 이것을 넣어야 원을 돌 때 psi_d 가 늦지 않음
s = add_subsys(m, 'RefModel', [xy(1) xy(2) xy(1)+170 xy(2)+140], {'psi_cmd','r_cmd','psi','nav_ok','gate_u'}, ...
               {'psi_ref','r_ref'}, gnc_colour('guidance'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Ref'], 'Position',[300 40 480 260]);
sl_fcn(s, 'Ref', strjoin({
  'function [psi_d, r_d] = Ref(psi_c, r_c, psi, ok, gu, p, Ts)'
  '%#codegen'
  '%  p = [wn zeta r_max]. 항법이 처음 유효해지는 순간 psi_d = 지금 선수각에서 시작'
  '%  선수각을 따라가는 모드(gu = 1: LOS · 선회 · 회피)에서만 고름. 위치유지 · 접안(gu = 0)은 지령 그대로 —'
  '%  거기서 고르면 제자리 선회가 늦어지며 WP2 부표 0.2 m 까지 붙음 (2026-12-12 오프라인)'
  'persistent pd rd init'
  'if isempty(init), init = 0; pd = 0; rd = 0; end'
  'if ok < 0.5 || init < 0.5'
  '    pd = psi;  rd = 0;  init = double(ok > 0.5);'
  'end'
  'if gu < 0.5'
  '    pd = psi_c;  rd = r_c;  psi_d = pd;  r_d = rd;  return'
  'end'
  'e = atan2(sin(psi_c - pd), cos(psi_c - pd));'
  'a = p(1)^2*e + 2*p(2)*p(1)*(r_c - rd);'
  'rd = min(max(rd + Ts*a, -p(3)), p(3));'
  'pd = pd + Ts*rd;  pd = atan2(sin(pd), cos(pd));'
  'psi_d = pd;  r_d = rd;'}, newline));
add_block('simulink/Sources/Constant', [s '/P'],  'Value','ref_prm', 'Position',[150 300 220 325]);
add_block('simulink/Sources/Constant', [s '/Ts'], 'Value','Ts_ctrl', 'Position',[150 350 220 375]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('psi_cmd/1','Ref/1');  L('r_cmd/1','Ref/2');  L('psi/1','Ref/3');  L('nav_ok/1','Ref/4');
L('gate_u/1','Ref/5');  L('P/1','Ref/6');  L('Ts/1','Ref/7');
L('Ref/1','psi_ref/1');  L('Ref/2','r_ref/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addGpsImuSub(m, xy)
% GPS · IMU 구독 — 원자료만 꺼내 태그로 (계산은 NavGpsImu 에서. 오프라인과 같은 블록을 쓰려고 나눔)
o = {'s_gnew','s_lat','s_lon','s_gt','s_inew','s_qx','s_qy','s_qz','s_qw','s_wz'};
s = add_subsys(m, 'GpsImuSub', [xy(1) xy(2) xy(1)+170 xy(2)+220], {}, o, gnc_colour('ros'));
add_block('ros2lib/Subscribe', [s '/GpsSub'], 'Position',[80 50 210 170]);
set_param([s '/GpsSub'], 'topicSource','Specify your own', 'topic','/wamv/sensors/gps/gps/fix', ...
          'messageType','sensor_msgs/NavSatFix', 'sampleTime','Ts_ctrl', 'QOSDepth','1');
add_block('simulink/Signal Routing/Bus Selector', [s '/SelG'], 'Position',[300 60 350 220]);
set_param([s '/SelG'], 'OutputSignals','latitude,longitude,header.stamp.sec,header.stamp.nanosec');
add_block('ros2lib/Subscribe', [s '/ImuSub'], 'Position',[80 350 210 470]);
set_param([s '/ImuSub'], 'topicSource','Specify your own', 'topic','/wamv/sensors/imu/imu/data', ...
          'messageType','sensor_msgs/Imu', 'sampleTime','Ts_ctrl', 'QOSDepth','1');
add_block('simulink/Signal Routing/Bus Selector', [s '/SelI'], 'Position',[300 360 350 560]);
set_param([s '/SelI'], 'OutputSignals','orientation.x,orientation.y,orientation.z,orientation.w,angular_velocity.z');
L = @(a,b) add_line(s, a, b, 'autorouting','on');
D = @(nm, y) add_block('simulink/Signal Attributes/Data Type Conversion', [s '/' nm], ...
          'OutDataTypeStr','double', 'Position',[420 y 470 y+24]);
D('Dgn', 20);  D('Dsec', 160);  D('Dns', 200);  D('Din', 330);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Stamp'], 'Position',[520 150 600 220]);
sl_fcn(s, 'Stamp', strjoin({'function t = Stamp(sec, ns)', '%#codegen', 't = sec + 1e-9*ns;'}, newline));
L('GpsSub/1','Dgn/1');  L('Dgn/1','s_gnew/1');
L('GpsSub/2','SelG/1');  L('SelG/1','s_lat/1');  L('SelG/2','s_lon/1');
L('SelG/3','Dsec/1');  L('SelG/4','Dns/1');  L('Dsec/1','Stamp/1');  L('Dns/1','Stamp/2');  L('Stamp/1','s_gt/1');
L('ImuSub/1','Din/1');  L('Din/1','s_inew/1');
L('ImuSub/2','SelI/1');
L('SelI/1','s_qx/1');  L('SelI/2','s_qy/1');  L('SelI/3','s_qz/1');  L('SelI/4','s_qw/1');  L('SelI/5','s_wz/1');
Simulink.BlockDiagram.arrangeSystem(s);
end

function addFakeGpsImu(m, xy)
% 오프라인 가짜 GPS · IMU — 참값에서 가제보 센서와 같은 꼴의 원자료를 만듦
%   GPS: 안테나(선체 뒤 0.85 m) 자리의 위경도, 20 Hz (= Ts_ctrl), 시각 = 시뮬 시각
%   IMU: ENU 자세 쿼터니언, 자이로 z (ENU 위 +) 에 바이어스 gyro_bias_sim
o = {'s_gnew','s_lat','s_lon','s_gt','s_inew','s_qx','s_qy','s_qz','s_qw','s_wz'};
s = add_subsys(m, 'FakeGpsImu', [xy(1) xy(2) xy(1)+170 xy(2)+220], {'x_t','y_t','psi_t','r_t'}, o, ...
               gnc_colour('measurement'));
add_block('simulink/Sources/Clock', [s '/Clk'], 'Position',[80 300 110 330]);
add_block('simulink/Discrete/Zero-Order Hold', [s '/ZClk'], 'SampleTime','Ts_ctrl', 'Position',[150 300 180 330]);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Sens'], 'Position',[300 40 480 400]);
sl_fcn(s, 'Sens', strjoin({
  'function [gnew, lat, lon, gt, inew, qx, qy, qz, qw, wz] = Sens(N, E, psi, r, t, p, bias)'
  '%#codegen'
  'Na = N + p(8) - p(5)*cos(psi);   Ea = E + p(9) - p(5)*sin(psi);   % 안테나 자리'
  'lat = p(1) + p(3)*Na;   lon = p(2) + p(4)*Ea;'
  'gnew = 1;  inew = 1;  gt = t;'
  'yaw = pi/2 - psi;'
  'qx = 0;  qy = 0;  qz = sin(yaw/2);  qw = cos(yaw/2);'
  'wz = -r + bias;'}, newline));
add_block('simulink/Sources/Constant', [s '/P'], 'Value','nav_prm',       'Position',[150 360 220 385]);
add_block('simulink/Sources/Constant', [s '/B'], 'Value','gyro_bias_sim', 'Position',[150 410 220 435]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('x_t/1','Sens/1');  L('y_t/1','Sens/2');  L('psi_t/1','Sens/3');  L('r_t/1','Sens/4');
L('Clk/1','ZClk/1');  L('ZClk/1','Sens/5');  L('P/1','Sens/6');  L('B/1','Sens/7');
for k = 1:numel(o), L(sprintf('Sens/%d',k), [o{k} '/1']); end
Simulink.BlockDiagram.arrangeSystem(s);
end

function addNavGpsImu(m, xy)
% 항법 — GPS · IMU 원자료 -> 선체 중심 NED 위치 · 선수각 · 선체 속도 · 요레이트 (오프라인 · VRX 같은 블록)
i = {'s_gnew','s_lat','s_lon','s_gt','s_inew','s_qx','s_qy','s_qz','s_qw','s_wz'};
o = {'x_n','y_n','psi','u','v','r','beta','nav_ok'};
s = add_subsys(m, 'NavGpsImu', [xy(1) xy(2) xy(1)+170 xy(2)+240], i, o, gnc_colour('ros'));
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Fuse'], 'Position',[300 40 480 520]);
sl_fcn(s, 'Fuse', navFuseCode());
add_block('simulink/Sources/Constant', [s '/P'],  'Value','nav_prm', 'Position',[150 560 220 585]);
add_block('simulink/Sources/Constant', [s '/Ts'], 'Value','Ts_ctrl', 'Position',[150 610 220 635]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
for k = 1:numel(i), L([i{k} '/1'], sprintf('Fuse/%d',k)); end
L('P/1', sprintf('Fuse/%d', numel(i)+1));  L('Ts/1', sprintf('Fuse/%d', numel(i)+2));
for k = 1:numel(o), L(sprintf('Fuse/%d',k), [o{k} '/1']); end
Simulink.BlockDiagram.arrangeSystem(s);
end

function c = navFuseCode()
c = strjoin({
'function [x_n, y_n, psi, u, v, r, beta, nav_ok] = Fuse(gnew, lat, lon, gt, inew, qx, qy, qz, qw, wz, p, Ts)'
'%#codegen'
'%  p = [위도0 경도0 deg/m북 deg/m동 안테나뒤 tau_v tau_r 원점북 원점동 안테나높이]'
'%  1) IMU — 선수각 psi = 90 deg - ENU yaw,  요레이트 r = -자이로z (ENU 위 + -> NED 아래 +), 1 차 저역'
'%  2) GPS — 위경도 -> 북·동 m, IMU 자세로 돌린 안테나 팔(뒤 0.85 · 위 1.30 m)을 빼 선체 중심으로'
'%  3) 속도 — 선체 중심 위치를 GPS 시각 간격으로 미분 -> 1 차 저역 -> 선체 축으로 돌림 (u 앞, v 우현)'
'%  4) GPS 가 안 온 스텝은 마지막 속도로 위치를 앞질러 봄 (지연 보상)'
'%  첫 GPS · IMU 를 받기 전에는 nav_ok 0 — 미션을 Start 에 붙잡아 둠'
'persistent hg hi Nc Ec Np Ep tp vN vE ps rs age q'
'if isempty(hg)'
'    hg = 0; hi = 0; Nc = 0; Ec = 0; Np = 0; Ep = 0; tp = 0; vN = 0; vE = 0; ps = 0; rs = 0; age = 0; q = [0 0 0 1];'
'end'
'if inew > 0.5 && (qw ~= 0 || qz ~= 0)'
'    q = [qx qy qz qw];'
'    yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz));'
'    a = pi/2 - yaw;  ps = atan2(sin(a), cos(a));'
'    if hi < 0.5, rs = -wz; else, rs = rs + Ts/(p(7) + Ts)*(-wz - rs); end'
'    hi = 1;'
'end'
'if gnew > 0.5 && lat ~= 0 && hi > 0.5'
'    Na = (lat - p(1))/p(3);   Ea = (lon - p(2))/p(4);'
'    %  안테나 팔 l = [-뒤, 0, 높이] (선체 FLU) 을 IMU 자세로 ENU 로 돌려 뺌 — 롤 · 피치 흔들림까지 지움'
'    x = q(1); y = q(2); z = q(3); w = q(4);  lx = -p(5);  lz = p(10);'
'    dE = (1 - 2*(y*y + z*z))*lx + 2*(x*z + w*y)*lz;'
'    dN = 2*(x*y + w*z)*lx + 2*(y*z - w*x)*lz;'
'    Nn = Na - dN - p(8);   En = Ea - dE - p(9);'
'    if hg > 0.5'
'        dt = gt - tp;'
'        %  5 m/s 넘는 위치 뜀은 배가 낼 수 없는 값 — 출발선에 다시 놓기(set_pose) 같은 순간이동. 속도에 안 넣음'
'        if dt > 1e-3 && dt < 1 && sqrt((Nn - Np)^2 + (En - Ep)^2)/dt < 5'
'            k = dt/(p(6) + dt);'
'            vN = vN + k*((Nn - Np)/dt - vN);'
'            vE = vE + k*((En - Ep)/dt - vE);'
'        end'
'    end'
'    Np = Nn;  Ep = En;  tp = gt;  Nc = Nn;  Ec = En;  age = 0;  hg = 1;'
'else'
'    age = min(age + Ts, 0.5);'
'end'
'x_n = Nc + vN*age;   y_n = Ec + vE*age;'
'psi = ps;  r = rs;'
'u =  cos(ps)*vN + sin(ps)*vE;'
'v = -sin(ps)*vN + cos(ps)*vE;'
'beta = atan2(v, u);'
'nav_ok = double(hg > 0.5 && hi > 0.5);'}, newline);
end

function addGoalPublisher(m, xy)
% 회피기에게 "지금 어디로 가려는가" — 지금 쫓는 웨이포인트를 월드 ENU 로 (W09)
s = add_subsys(m, 'GoalPublisher', [xy(1) xy(2) xy(1)+170 xy(2)+80], {}, {}, gnc_colour('ros'));
add_block('simulink/Signal Routing/From', [s '/Fr_goal'], 'GotoTag','goal', 'Position',[40 100 110 125]);
add_block('simulink/Signal Routing/Demux', [s '/Dmx'], 'Outputs','2', 'Position',[160 90 165 150]);
add_block('ros2lib/Blank Message', [s '/Blank'], 'Position',[220 30 320 70]);
set_param([s '/Blank'], 'entityType','geometry_msgs/Point', 'messageType','geometry_msgs/Point', 'SampleTime','Ts_ctrl');
add_block('simulink/Signal Routing/Bus Assignment', [s '/Asg'], 'Position',[400 40 480 160]);
set_param([s '/Asg'], 'AssignedSignals','x,y');
add_block('ros2lib/Publish', [s '/Pub'], 'Position',[560 80 680 120]);
set_param([s '/Pub'], 'topicSource','Specify your own', 'topic','/usv/state/goal_enu', 'messageType','geometry_msgs/Point');
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('Fr_goal/1','Dmx/1');  L('Blank/1','Asg/1');
L('Dmx/2','Asg/2');      L('Dmx/1','Asg/3');     % ENU x = 동, y = 북
L('Asg/1','Pub/1');
end

function addModePublisher(m, xy)
% GCS 가 보는 현재 구간 — Stateflow 의 task · mode 를 그대로 낸다 (D3)
s = add_subsys(m, 'ModePublisher', [xy(1) xy(2) xy(1)+170 xy(2)+80], {}, {}, gnc_colour('ros'));
nm = {'task','mode'};
for k = 1:2
    y = 60 + (k-1)*150;
    add_block('simulink/Signal Routing/From', [s '/Fr_' nm{k}], 'GotoTag', nm{k}, 'Position',[40 y+30 110 y+55]);
    add_block('ros2lib/Blank Message', [s '/Blank' nm{k}], 'Position',[160 y-10 260 y+30]);
    set_param([s '/Blank' nm{k}], 'entityType','std_msgs/Float64', 'messageType','std_msgs/Float64', 'SampleTime','Ts_ctrl');
    add_block('simulink/Signal Routing/Bus Assignment', [s '/Asg' nm{k}], 'Position',[340 y-10 420 y+60]);
    set_param([s '/Asg' nm{k}], 'AssignedSignals','data');
    add_block('ros2lib/Publish', [s '/Pub' nm{k}], 'Position',[500 y 620 y+40]);
    set_param([s '/Pub' nm{k}], 'topicSource','Specify your own', 'topic', ['/tp/mission/' nm{k}], ...
              'messageType','std_msgs/Float64');
    add_line(s, ['Blank' nm{k} '/1'], ['Asg' nm{k} '/1'], 'autorouting','on');
    add_line(s, ['Fr_' nm{k} '/1'],   ['Asg' nm{k} '/2'], 'autorouting','on');
    add_line(s, ['Asg' nm{k} '/1'],   ['Pub' nm{k} '/1'], 'autorouting','on');
end
end

% =====================================================================
% 로깅 · 화면 · 자동 정지
% =====================================================================
function addLivePlots(m, xy)
% 실시간 플롯 넷 (D4~D7) — 지령 대비 실제를 주행 중에. 이너 루프 셋과 아우터 루프 하나를 칸을 나눠 그림
s = add_subsys(m, 'LivePlots', [xy(1) xy(2) xy(1)+170 xy(2)+80], {}, {}, gnc_colour('measurement'));
pairs = {'psi_ref','psi'; 'u_cmd','u'; 'v_cmd','v'};
for k = 1:3
    y = 60 + (k-1)*120;
    add_block('simulink/Signal Routing/From', [s '/Fa' num2str(k)], 'GotoTag', pairs{k,1}, 'Position',[40 y 110 y+22]);
    add_block('simulink/Signal Routing/From', [s '/Fb' num2str(k)], 'GotoTag', pairs{k,2}, 'Position',[40 y+40 110 y+62]);
    add_block('simulink/Signal Routing/Mux', [s '/Mx' num2str(k)], 'Inputs','2', 'Position',[260 y 265 y+62]);
    if k == 1
        add_block('simulink/Math Operations/Gain', [s '/Dg'], 'Gain','180/pi', 'Position',[310 y+15 360 y+45]);
        add_line(s, 'Fa1/1','Mx1/1', 'autorouting','on');  add_line(s, 'Fb1/1','Mx1/2', 'autorouting','on');
        add_line(s, 'Mx1/1','Dg/1');
    else
        add_line(s, ['Fa' num2str(k) '/1'], ['Mx' num2str(k) '/1'], 'autorouting','on');
        add_line(s, ['Fb' num2str(k) '/1'], ['Mx' num2str(k) '/2'], 'autorouting','on');
    end
end
xy4 = {'x_ref','x_n','y_ref','y_n'};
for k = 1:4
    add_block('simulink/Signal Routing/From', [s '/Fx' num2str(k)], 'GotoTag', xy4{k}, ...
              'Position',[40 420+(k-1)*35 110 442+(k-1)*35]);
end
add_block('simulink/Signal Routing/Mux', [s '/Mx4'], 'Inputs','4', 'Position',[260 420 265 545]);
for k = 1:4, add_line(s, ['Fx' num2str(k) '/1'], sprintf('Mx4/%d',k), 'autorouting','on'); end
add_block('simulink/Sinks/Scope', [s '/Live'], 'Position',[480 120 560 400]);
set_param([s '/Live'], 'NumInputPorts','4');
try, set_param([s '/Live'], 'LayoutDimensions','[4 1]'); catch, end
try, set_param([s '/Live'], 'TimeSpan','120'); catch, end
add_line(s, 'Dg/1',  'Live/1', 'autorouting','on');
add_line(s, 'Mx2/1', 'Live/2', 'autorouting','on');
add_line(s, 'Mx3/1', 'Live/3', 'autorouting','on');
add_line(s, 'Mx4/1', 'Live/4', 'autorouting','on');
sl_note(s, 'n_l', ['칸 1 선수각 [deg] psi_ref vs psi  (D4)' newline '칸 2 전진 [m/s] u_cmd vs u  (D5)' newline ...
    '칸 3 횡 [m/s] v_cmd vs v  (D6)' newline '칸 4 위치 [m] x_ref · x_n · y_ref · y_n  (D7)'], 40, 600);
end

function addGcs(m, xy)
% GCS (D1~D3) — 위성지도 위 항적 · 선체 선수방향 · Stateflow 현재 상태. TP_gcs_tp.m 이 그림
%   **모니터링 전용** — 이 상자는 출력이 없다. 지령은 Mission -> OuterLoop -> InnerLoop -> Thrusters 만 냄 (4-G)
%   gcs_dt 초마다 한 번 부름 (MATLAB Function 은 그림을 못 그려 coder.extrinsic 으로 부름 — 강의 TP_gcs 와 같은 꼴)
tags = {'x_n','y_n','psi','u','v','r','psi_ref','u_cmd','v_cmd','x_ref','y_ref', ...
        'task','mode','bay_k','bay_lock','tdir','s_lock','s_lat','s_lon','nav_ok','oa'};
s = add_subsys(m, 'Gcs', [xy(1) xy(2) xy(1)+170 xy(2)+80], {}, {}, gnc_colour('measurement'));
n = numel(tags);
add_block('simulink/Signal Routing/Mux', [s '/Mx'], 'Inputs', num2str(n), 'Position',[220 40 225 40+25*n]);
for k = 1:n
    add_block('simulink/Signal Routing/From', [s '/F_' tags{k}], 'GotoTag', tags{k}, ...
              'Position',[40 30+25*k 120 48+25*k]);
    add_block('simulink/Signal Attributes/Data Type Conversion', [s '/D_' tags{k}], 'OutDataTypeStr','double', ...
              'Position',[140 30+25*k 180 48+25*k]);
    add_line(s, ['F_' tags{k} '/1'], ['D_' tags{k} '/1']);
    add_line(s, ['D_' tags{k} '/1'], sprintf('Mx/%d', k));
end
add_block('simulink/Sources/Digital Clock', [s '/Clk'], 'SampleTime','Ts_ctrl', 'Position',[220 620 280 650]);
add_block('simulink/Sources/Constant', [s '/Every'], 'Value','gcs_on*max(1, round(gcs_dt/Ts_ctrl))', ...
          'Position',[220 680 330 705]);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Draw'], 'Position',[400 250 540 400]);
sl_fcn(s, 'Draw', strjoin({
  'function Draw(v, t, every)'
  '%#codegen'
  '%  every 스텝마다 한 번 TP_gcs_tp 를 부른다. every = 0 이면 부르지 않음 (gcs_on = 0)'
  'coder.extrinsic(''TP_gcs_tp'');'
  'persistent k'
  'if isempty(k), k = 0; end'
  'if every < 1, return; end'
  'k = k + 1;'
  'if k >= every, k = 0; TP_gcs_tp(v, t); end'}, newline));
add_line(s, 'Mx/1', 'Draw/1', 'autorouting','on');
add_line(s, 'Clk/1', 'Draw/2', 'autorouting','on');
add_line(s, 'Every/1', 'Draw/3', 'autorouting','on');
sl_note(s, 'n_g', ['GCS — 모니터링 전용 (출력 없음). 위성지도 · 항적 · 선수방향 · Stateflow 상태 · 지령 대비 실제' newline ...
    'v 의 순서는 TP_gcs_tp.m 머리말의 표와 같다'], 40, 760);
end

function addAutoStop(m, xy)
% Finish 에 들어가고 finish_hold_s 초 뒤 멈춘다
s = add_subsys(m, 'AutoStop', [xy(1) xy(2) xy(1)+170 xy(2)+80], {}, {}, gnc_colour('measurement'));
add_block('simulink/Signal Routing/From', [s '/Fr_task'], 'GotoTag','task', 'Position',[40 60 110 82]);
add_block('simulink/User-Defined Functions/MATLAB Function', [s '/Done'], 'Position',[200 40 330 140]);
sl_fcn(s, 'Done', strjoin({
  'function stop = Done(task, n_last, Ts, hold_s)'
  '%#codegen'
  'persistent tk'
  'if isempty(tk), tk = 0; end'
  'if task >= n_last, tk = tk + Ts; else, tk = 0; end'
  'stop = double(tk >= hold_s);'}, newline));
add_block('simulink/Sources/Constant', [s '/N'],  'Value','n_task',        'Position',[40 100 110 122]);
add_block('simulink/Sources/Constant', [s '/Ts'], 'Value','Ts_ctrl',       'Position',[40 140 110 162]);
add_block('simulink/Sources/Constant', [s '/H'],  'Value','finish_hold_s', 'Position',[40 180 110 202]);
add_block('simulink/Sinks/Stop Simulation', [s '/Stop'], 'Position',[400 70 440 110]);
L = @(a,b) add_line(s, a, b, 'autorouting','on');
L('Fr_task/1','Done/1'); L('N/1','Done/2'); L('Ts/1','Done/3'); L('H/1','Done/4'); L('Done/1','Stop/1');
end

% =====================================================================
% 최상위 배선 도우미 — 포트 옆에 From / Goto 를 세운다
% =====================================================================
function feed(m, blk, tags)
for k = 1:numel(tags)
    if isempty(tags{k}), continue; end
    p = port_xy(m, blk, 'Inport', k);
    nm = sprintf('Fr_%s_%s', blk, tags{k});
    add_block('simulink/Signal Routing/From', [m '/' nm], 'GotoTag', tags{k}, ...
              'Position', [p(1)-130 p(2)-10 p(1)-50 p(2)+10]);
    add_line(m, [nm '/1'], sprintf('%s/%d', blk, k));
end
end

function emit(m, blk, tags)
for k = 1:numel(tags)
    p = port_xy(m, blk, 'Outport', k);
    G(m, tags{k}, p(1)+50, p(2)-10);
    add_line(m, sprintf('%s/%d', blk, k), ['Go_' tags{k} '/1']);
end
end

function G(m, tag, x, y)
add_block('simulink/Signal Routing/Goto', [m '/Go_' tag], 'Position', [x y x+80 y+20], ...
          'GotoTag', tag, 'TagVisibility','global');
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
