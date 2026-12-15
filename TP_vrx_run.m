function R = TP_vrx_run(T_end)
% TP_VRX_RUN  해양누리공원 VRX 와 연동해 TP_1_vrx 를 돌리고 TP_judge 로 잰다
%
%   >> setup          % 한 번 — 변수 · 기하 · 모델 · ROS 도메인 · 실행 설정 (in_vrx)
%   >> TP_vrx_run        % 가제보가 떠 있고 배를 푼 뒤. Finish 에 들면 스스로 멈춤
%   >> TP_vrx_run(300)   % 상한만 바꿈
%
%   여기 남은 일은 **가제보가 떠 있어야 할 수 있는 것**뿐
%     1. 토픽 확인 — 참값 오도메트리 · 선수추진기 · (있으면) /vfh/command
%     2. RTF 측정 · 출발 자리 확인 — 페이싱은 실측 RTF 그대로
%     3. 실행 -> 추력 0 -> 판정 · 보고서 · 그림

if evalin('base', '~exist(''tp_ready'',''var'') || ~tp_ready'), evalin('base', 'setup'); end
b   = @(n) evalin('base', n);
in  = b('in_vrx');
TOP = '/wamv/sensors/position/ground_truth_odometry';
BOW = '/wamv/thrusters/bow/thrust';
if nargin >= 1 && ~isempty(T_end), in = in.setModelParameter('StopTime', num2str(T_end)); end

%% 1. 토픽
tl = ros2('topic', 'list');
if ~any(strcmp(tl, TOP)), error('TP_vrx_run:novrx', '%s 가 없다 — 가제보가 떠 있는가 · ROS_DOMAIN_ID %s 가 같은가', TOP, getenv('ROS_DOMAIN_ID')); end
if ~any(strcmp(tl, BOW)), error('TP_vrx_run:nobow', '%s 가 없다 — 선수추진기 없는 배로는 옆걸음 불가', BOW); end
has_vfh = any(strcmp(tl, '/vfh/command'));
fprintf('1) 토픽 %d 개 · 선수추진기 있음 · 회피기 %s\n', numel(tl), ternary(has_vfh, '있음', '없음 (장애물 구간은 지도 경로만)'));

%% 2. RTF · 출발 자리
[RTF, n0, e0] = measureRTF(TOP, b('rtf_probe_s'));
st = b('course.start');
fprintf('2) RTF %.3f · 출발 (북 %.2f, 동 %.2f)\n', RTF, n0, e0);
if hypot(n0 - st(1), e0 - st(2)) > 2
    warning('TP_vrx_run:start', '배가 출발선 (%.0f, %.0f) 에서 %.1f m 떨어져 있다 — 가제보를 새로 띄울 것', ...
            st(1), st(2), hypot(n0 - st(1), e0 - st(2)));
end
RTF = min(max(RTF, 0.05), 1.0);
in  = in.setModelParameter('PacingRate', num2str(RTF));

%% 3. 실행 · 판정
fprintf('3) TP_1_vrx 실행 (페이싱 %.3f)\n', RTF);
assignin('base', 'tp_in_runfile', true);       % StopFcn 의 자동 판정을 건너뜀 (추력 0 은 StopFcn 이 보냄)
c = onCleanup(@() assignin('base', 'tp_in_runfile', false));
fclose(fopen(fullfile(b('tp_results'), 'logs', 'go'), 'w'));   % run_all.sh --matlab 이 이것을 보고, 모델이 몇 초 돈 뒤 release.sh (배 풀기)
w = tic;  out = sim(in);  wall = toc(w);
fprintf('   시뮬 %.0f s / 벽시계 %.0f s\n', out.log_task.Time(end), wall);
R = TP_judge(out);
R.RTF = RTF;  R.wall = wall;  R.start = [n0 e0];
TP_report(R, 'vrx');
TP_plot(out, R, 'vrx');
save(fullfile(b('tp_results'), 'TP_vrx.mat'), 'R', 'out');
end

% =====================================================================
function [RTF, n0, e0] = measureRTF(topic, sec)
nd = ros2node(sprintf('/tp_rtf_probe_%d', randi(9999)));
s  = ros2subscriber(nd, topic, 'nav_msgs/Odometry');
m0 = receive(s, 20);  w = tic;
t0 = double(m0.header.stamp.sec) + double(m0.header.stamp.nanosec)*1e-9;
e0 = m0.pose.pose.position.x;   n0 = m0.pose.pose.position.y;          % ENU -> NED
pause(sec);
m1 = receive(s, 20);  dw = toc(w);
t1 = double(m1.header.stamp.sec) + double(m1.header.stamp.nanosec)*1e-9;
RTF = (t1 - t0) / dw;
clear s nd
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
