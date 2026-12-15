function R = TP_judge(out)
% TP_JUDGE  주행 기록(out)을 요구조건 4 장의 채점 항목으로 잰다 — 오프라인 · VRX 공통
%   R = TP_judge(out)       base workspace 의 setup 값을 함께 읽는다
%   접촉은 **선체 사각형(4.9 x 2.46 m)** 과 장애물 사이 최소거리 < 0 으로 본다
%   (VRX 에서는 /vrx/contacts 가 진짜 판정. 이것은 같은 기준의 기하 계산)

b = @(n) evalin('base', n);
task_tab = b('task_tab');  names = b('task_names');  loiter_tab = b('loiter_tab');
dock_q = b('dock_q');  C = evalin('base', 'C');                 % setup 13 절
T = @(n) find(strcmp(names, n));

g  = @(n) squeeze(out.(['log_' n]).Data);
t  = out.log_task.Time(:);
task = g('task');  N = g('x_n');  E = g('y_n');  psi = g('psi');  u = g('u');  v = g('v');
psr = g('psi_ref'); uc = g('u_cmd');  vc = g('v_cmd');  xr = g('x_ref');  yr = g('y_ref');
ph = g('phase');  dc = g('d_c');  gu = g('gate_u');  oa = g('oa');
%  판정은 **참값**으로 (VRX: 가제보 오도메트리 · 오프라인: 운동모델). 제어가 쓴 것은 GPS · IMU 항법(x_n …)
R = struct();
if any(strcmp(out.who, 'log_x_t'))
    Nh = N;  Eh = E;  ph_h = psi;  uh = u;  vh = v;
    N = g('x_t');  E = g('y_t');  psi = g('psi_t');  u = g('u_t');  v = g('v_t');
    ok = task >= 1;
    R.nav_pos_rms = sqrt(mean((Nh(ok)-N(ok)).^2 + (Eh(ok)-E(ok)).^2));
    R.nav_pos_max = max(hypot(Nh(ok)-N(ok), Eh(ok)-E(ok)));
    R.nav_psi_rms = sqrt(mean(atan2(sin(ph_h(ok)-psi(ok)), cos(ph_h(ok)-psi(ok))).^2))*180/pi;
    R.nav_vel_rms = sqrt(mean((uh(ok)-u(ok)).^2 + (vh(ok)-v(ok)).^2));
else
    R.nav_pos_rms = NaN;  R.nav_pos_max = NaN;  R.nav_psi_rms = NaN;  R.nav_vel_rms = NaN;
end
ssa = @(a) atan2(sin(a), cos(a));
spd = hypot(u, v);
dt = median(diff(t));

k1 = find(task >= 1, 1);   kf = find(task >= numel(names), 1);
R.t_start = t(k1);
if isempty(kf), R.t_finish = NaN; else, R.t_finish = t(kf) - t(k1); end
R.finished = ~isempty(kf);

%% 상태 전이 기록 (C1)
ch = unique([k1; find(diff(task) ~= 0) + 1]);
R.log = table(t(ch) - t(k1), task(ch), 'VariableNames', {'t_s','task'});
R.order_ok = isequal(task(ch)', 1:max(task(ch)));

%% 접촉 — 선체 둘레 점과 장애물 (0.2 s 마다)
kk = k1:max(1, round(0.2/dt)):numel(t);
[clr, who] = hull_clear(N(kk), E(kk), psi(kk), C);
cont = clr < 0;
ev = find(diff([0; cont]) == 1);
R.contacts = numel(ev);
R.contact_with = unique(who(ev))';
R.min_clear = min(clr);
R.clear_t = t(kk) - t(k1);  R.clear = clr;

%% A1 항로추종 — 게이트 북선을 지나는 순간의 동 좌표
in1 = task == T('Gates') | task == T('WP1_Hold');
R.gate_err = nan(1,6);  R.gate_t = nan(1,6);
for i = 1:6
    gN = C.gates(i,1);
    k = find(in1(1:end-1) & N(1:end-1) < gN & N(2:end) >= gN, 1);
    if ~isempty(k)
        a = (gN - N(k)) / (N(k+1) - N(k));
        R.gate_err(i) = E(k) + a*(E(k+1) - E(k)) - C.gates(i,3);
        R.gate_t(i)   = t(k) - t(k1);
    end
end
okg = abs(R.gate_err) <= 4.5 - 1.23;
okg = okg & [true, diff(R.gate_t) > 0];
R.gates_pass = sum(okg);
%  카메라 — 게이트 구간에서 카메라 방위로 조향한 시간 비율 (3-1 의 "중심 방위를 따라가는 유도")
if any(strcmp(out.who, 'log_cam_used'))
    cu = g('cam_used');  ig = task == T('Gates');  ie = task == T('ExitGate');
    R.cam_gates = mean(cu(ig));  R.cam_exit = mean(cu(ie));
else
    R.cam_gates = NaN;  R.cam_exit = NaN;
end

%% A2 · A3 위치유지
hk = find(task_tab(:,5) > 0 & task_tab(:,1) == 3);
R.hold = struct('task',{},'name',{},'ring',{},'stop5',{},'best_s',{},'rms',{});
for j = hk'
    if ~any(strcmp(names{j}, {'WP1_Hold','WP2_Hold'})), continue; end   % 판정 대상은 WP 둘뿐
    s = task == j;
    ring = s & dc <= 5;
    st = ring & spd <= 0.1;
    best = maxrun(st) * dt;
    kin = find(ring, 1);
    rms = NaN;
    if ~isempty(kin)
        w = s & t >= t(kin) + 10;
        if any(w), rms = sqrt(mean((xr(w) - N(w)).^2 + (yr(w) - E(w)).^2)); end
    end
    R.hold(end+1) = struct('task', j, 'name', names{j}, 'ring', any(ring), ...
                           'stop5', best >= 5, 'best_s', best, 'rms', rms);
end

%% A4 · B3 도킹
s = task == T('Dock');  sw = s & ph == 2;
R.dock.sway_s  = sum(sw) * dt;
if any(sw)
    R.dock.epsi_max = max(abs(ssa(psi(sw) - dock_q(3)))) * 180/pi;
    R.dock.u_max    = max(abs(u(sw)));
    R.dock.v03_s    = sum(abs(v(sw)) > 0.3) * dt;
    R.dock.v_rms    = sqrt(mean((vc(sw) - v(sw)).^2));
else
    [R.dock.epsi_max, R.dock.u_max, R.dock.v03_s, R.dock.v_rms] = deal(NaN);
end
R.dock.B3 = [R.dock.epsi_max <= 5, R.dock.u_max <= 0.25, R.dock.v03_s >= 2];
ke = find(s, 1, 'last');
R.dock.inside = false;  R.dock.bay = NaN;
if ~isempty(ke)
    cn = hull_pts(N(ke), E(ke), psi(ke), C.hull, 2);
    for bi = 1:3
        e0 = C.bays_e(bi);
        inb = all(cn(:,2) > e0 - C.bay_hw & cn(:,2) < e0 + C.bay_hw & cn(:,1) > C.bay_n(1) & cn(:,1) < C.bay_n(2));
        if inb, R.dock.inside = true; R.dock.bay = bi; end
    end
    R.dock.end = [N(ke) E(ke) psi(ke)*180/pi];
    R.dock.stopped = spd(ke) <= 0.1;
end
kt = evalin('base', 'bay_true_k');               % 지정 표식이 놓인 베이 (월드의 정답)
R.dock.select_ok = R.dock.inside && R.dock.bay == kt;
R.dock.true_k = kt;
%  모델이 고른 베이 · 어떻게 골랐나 (1 카메라 확정 · 2 대체) · 언제
if any(strcmp(out.who, 'log_bay_k'))
    bk = g('bay_k');  bl = g('bay_lock');
    R.dock.sel_k = bk(end);  R.dock.lock = bl(end);
    kl = find(bl > 0.5, 1);  R.dock.lock_t = NaN;  if ~isempty(kl), R.dock.lock_t = t(kl); end
else
    [R.dock.sel_k, R.dock.lock, R.dock.lock_t] = deal(NaN);
end

%% A5 · B2 탐색 — 부표 기준 방위의 누적 변화 (+ 시계)
lk = find(task_tab(:,6) > 0)';
R.search = struct('task',{},'name',{},'sweep',{},'dir_ok',{},'rmin',{},'lock',{},'lock_t',{});
has_sl = any(strcmp(out.who, 'log_s_lock'));  if has_sl, sl = g('s_lock'); end
for j = lk
    s = task == j;
    if ~any(s), R.search(end+1) = struct('task',j,'name',names{j},'sweep',NaN,'dir_ok',false,'rmin',NaN,'lock',NaN,'lock_t',NaN); continue; end
    Lr = loiter_tab(task_tab(j,6), :);
    th = unwrap(atan2(E(s) - Lr(2), N(s) - Lr(1)));
    sw = (th(end) - th(1)) * 180/pi;
    R.search(end+1) = struct('task', j, 'name', names{j}, 'sweep', sw, ...
        'dir_ok', abs(sw) >= 360 && sign(sw) == sign(Lr(4)), ...
        'rmin', min(hypot(N(s) - Lr(1), E(s) - Lr(2))), 'lock', NaN, 'lock_t', NaN); %#ok<AGROW>
    %  방향을 어떻게 정했나 — 1 카메라 확정 · 2 대체(표 부호). 구간 시작부터 확정까지 몇 초
    if has_sl
        ks = find(s);  q = sl(ks);  R.search(end).lock = q(end);
        %  앞 구간의 확정이 한 스텝(task 지연) 남아 있으므로, 한 번 0 으로 풀린 뒤의 첫 확정을 봄
        k0 = find(q < 0.5, 1);
        if ~isempty(k0), kq = find(q(k0:end) > 0.5, 1) + k0 - 1; else, kq = []; end
        if ~isempty(kq), R.search(end).lock_t = t(ks(kq)) - t(ks(1)); end
    end
end

%% A6 장애물 · 경계 · 종료 게이트
s = task == T('Obstacle') | task == T('ExitGate');
inx = s & E < -31 & E > -69;
if any(inx)
    R.obs.box_margin = min(min(N(inx) + 46, -8 - N(inx)));
else
    R.obs.box_margin = NaN;
end
R.obs.in_box = R.obs.box_margin > C.hull(2)/2;
ko = find(s(1:end-1) & E(1:end-1) > -70 & E(2:end) <= -70, 1);
if isempty(ko), R.obs.exit_N = NaN;
else, R.obs.exit_N = N(ko); end
R.obs.exit_ok = R.obs.exit_N > -44 + 0.75 + 1.23 & R.obs.exit_N < -34 - 0.75 - 1.23;
R.obs.oa_s = sum(s & oa > 0.5) * dt;
w12 = kk(ismember(kk, find(s)));
R.obs.min_clear = min(clr(ismember(kk, w12)));

%% D4 ~ D7 실시간 플롯의 성능 수치 — 구간이 바뀐 뒤 5 s 는 과도로 뺌
tc = t(ch);  settle = true(size(t));
for c = tc', settle(t >= c & t < c + 5) = false; end
w = gu > 0.5 & settle;
R.D4_psi_rms = sqrt(mean(ssa(psr(w) - psi(w)).^2)) * 180/pi;
%  정상상태 — 구간이 바뀐 뒤 10 s · 웨이포인트를 바꾼 뒤 3 s 를 뺀 것 (요구조건 D4 의 '정상상태 오차')
st2 = true(size(t));
for c = tc', st2(t >= c & t < c + 10) = false; end
ye = g('y_e');  dje = find(abs(diff(ye)) > 1) + 1;          % 다리가 바뀌면 y_e 가 튐
for c = t(dje)', st2(t >= c & t < c + 3) = false; end
w2 = gu > 0.5 & st2;
R.D4_psi_rms_ss = sqrt(mean(ssa(psr(w2) - psi(w2)).^2)) * 180/pi;
%  기준 모델 앞의 날 지령(psi_cmd) 대비 — 고르게 하기 전의 값. 보고서에 함께 씀
if any(strcmp(out.who, 'log_psi_cmd'))
    pc = g('psi_cmd');  R.D4_raw_ss = sqrt(mean(ssa(pc(w2) - psi(w2)).^2)) * 180/pi;
else
    R.D4_raw_ss = NaN;
end
R.D5_u_rms   = sqrt(mean((uc(w) - u(w)).^2));
R.D6_v_rms   = R.dock.v_rms;
R.D7_xy_rms  = max([R.hold.rms]);

%% 점수 (A · B 의 주행 부분)
A1 = R.gates_pass;
A23 = 0;  for h = R.hold, A23 = A23 + 2*h.ring + 2*h.stop5; end
A4 = 4*R.dock.select_ok + 4*(R.dock.inside && R.dock.stopped);
A5 = 0;   for q = R.search, A5 = A5 + 2*(abs(q.sweep) >= 360) + 1*q.dir_ok; end
A6 = 0;
if R.obs.in_box && R.obs.exit_ok, A6 = max(0, 9 - 3*R.contacts); end
B1 = 8 * (R.finished && A1 == 6 && A23 == 8 && A4 == 8 && A5 == 9 && A6 == 9);
B2 = 4 * all([R.search.dir_ok]);
B3 = 2 * sum(R.dock.B3);
B4 = (R.t_finish <= 900) + (R.t_finish <= 450);
R.score = struct('A1',A1,'A2A3',A23,'A4',A4,'A5',A5,'A6',A6,'B1',B1,'B2',B2,'B3',B3,'B4',B4);
R.score.A = A1 + A23 + A4 + A5 + A6;   R.score.B = B1 + B2 + B3 + B4;
end

% ---------------------------------------------------------------------
function n = maxrun(x)
n = 0; c = 0;
for i = 1:numel(x)
    if x(i), c = c + 1; n = max(n, c); else, c = 0; end
end
end

function P = hull_pts(N, E, psi, hull, step)
%  선체 사각형 둘레 점 (step = 2 이면 네 모서리만)
L = hull(1)/2;  B = hull(2)/2;
if step == 2
    bx = [L L -L -L]';  by = [B -B -B B]';
else
    s = linspace(-1, 1, 7)';
    bx = [L*s; L*ones(5,1); L*s; -L*ones(5,1)];
    by = [B*ones(7,1); B*linspace(1,-1,5)'; -B*ones(7,1); B*linspace(-1,1,5)'];
end
P = [N + bx*cos(psi) - by*sin(psi), E + bx*sin(psi) + by*cos(psi)];
end

function [clr, who] = hull_clear(N, E, psi, C)
clr = inf(numel(N),1);  who = cell(numel(N),1);
nm = [C.cnames, C.rnames];
for k = 1:numel(N)
    P = hull_pts(N(k), E(k), psi(k), C.hull, 1);
    dc = sqrt((P(:,1) - C.circ(:,1)').^2 + (P(:,2) - C.circ(:,2)').^2) - C.circ(:,3)';
    dcm = min(dc, [], 1);
    dr = zeros(1, size(C.rect,1));
    for j = 1:size(C.rect,1)
        r = C.rect(j,:);  aN = cos(r(5));  aE = sin(r(5));
        s1 = (P(:,1) - r(1))*aN + (P(:,2) - r(2))*aE;
        s2 = -(P(:,1) - r(1))*aE + (P(:,2) - r(2))*aN;
        dd = hypot(max(abs(s1) - r(3), 0), max(abs(s2) - r(4), 0));
        inside = abs(s1) <= r(3) & abs(s2) <= r(4);
        dd(inside) = -1;
        dr(j) = min(dd);
    end
    [clr(k), i] = min([dcm, dr]);
    who{k} = nm{i};
end
end
