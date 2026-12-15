function out = TP_gcs_tp(v, t)
%TP_GCS_TP  텀프로젝트 GCS — 위성지도 위 항적 · 선체 선수방향 · 현재 모드, 지령 대비 실제 그래프 넷
%
%   **모니터링 전용** (요구조건 4-G · 규정 4.2(12)). 버튼 · 키 · 지령 출력이 없다.
%   제어명령은 모델(Mission -> OuterLoop -> InnerLoop -> Thrusters)이 내고, 이 창은 그 값을 **읽기만** 한다
%
%   모델의 Gcs 상자가 gcs_dt 초마다 부른다            TP_gcs_tp(v, t)
%   창을 미리 세움 (InitFcn)                          TP_gcs_tp('init')
%   그림 핸들 (캡처용)                                f = TP_gcs_tp()
%   마지막 화면을 PNG 로                              TP_gcs_tp('save', 파일)
%
%   강의 TP_manual/TP_gcs.m 을 출발점으로 고친 것 (요구조건 4-D 절의 안내대로)
%     - 조종 버튼 · 키 입력을 뺌 — 자율 주행이라 GCS 는 보기만 함
%     - 글상자에 **Stateflow 상태** (Mission · BayPick · TurnPick 세 영역) 를 더함  (D3)
%     - 그래프 넷을 **지령 대비 실제** 로 바꿈  (D4~D7)
%     - 항적은 **GPS 위경도 원자료** 를 그대로 얹음 (/wamv/sensors/gps/gps/fix)  (D1)
%     - 선체 모양을 항법 선수각으로 돌려 그림  (D2)
%
%   v 의 순서 — build_tp_models.m 의 addGcs 표와 같다. 순서가 곧 계약
%      1 x_n   2 y_n   3 psi   4 u   5 v   6 r        (항법 — GPS · IMU)
%      7 psi_ref   8 u_cmd   9 v_cmd   10 x_ref   11 y_ref   (지령)
%     12 task  13 mode  14 bay_k  15 bay_lock  16 tdir  17 s_lock   (Stateflow 출력)
%     18 s_lat  19 s_lon  (GPS 원자료 [deg])   20 nav_ok   21 oa (회피기 켜짐)

persistent G

if nargin == 0
    out = [];
    if ~isempty(G) && isvalid(G.fig), out = G.fig; end
    return
end
if ischar(v) || isstring(v)
    switch char(v)
        case 'init',  G = build();  warm(G);
        case 'save'
            if ~isempty(G) && isvalid(G.fig), exportgraphics(G.fig, t, 'Resolution', 110); end
    end
    if nargout, out = []; end
    return
end
if nargout, out = 1; end
v = double(v(:)).';
if isempty(G) || ~isvalid(G.fig), G = build(); end
if v(20) < 0.5, return; end                      % 항법이 서기 전 — 0 으로 채운 값은 그리지 않음
if t < G.tLast, G = build(); end                 % 새 실행 (모델 시각이 되돌아감) — 버퍼를 비움
G.tLast = t;

%% 기록
G.n = G.n + 1;
if G.n > size(G.D, 1), G.D(end + 4000, 1) = 0; end
G.D(G.n, :) = [t, v];
if G.n == 1, G.w0 = tic; G.t0 = t; end
if v(18) ~= 0, G.ng = G.ng + 1; G.gps(G.ng, :) = v(18:19); end
if G.ng >= size(G.gps, 1), G.gps(end + 4000, 1) = 0; end

%% 그림
draw(G, v, t);
drawnow limitrate

%% 녹화 — appdata 'TP_rec' 에 struct(dir, every) 를 두면 그 간격(모델 시간)마다 한 장
rec = getappdata(0, 'TP_rec');
if isstruct(rec) && t - G.tRec >= rec.every
    if ~isfolder(rec.dir), mkdir(rec.dir); end
    G.tRec = t;
    fr = getframe(G.fig);  im = fr.cdata;
    if size(im, 2) > 2000, im = im(1:2:end, 1:2:end, :); end
    imwrite(im, fullfile(rec.dir, sprintf('gcs_%013.0f_%07.1f.jpg', ...
            double(java.lang.System.currentTimeMillis()), t)), 'Quality', 90);
end
%  Finish 에 들면 마지막 화면을 results/gcs_final.png 로 남김 (보고서용)
if round(v(12)) == G.nTask && ~G.saved
    G.saved = true;
    try, exportgraphics(G.fig, fullfile(G.dir, 'results', 'gcs_final.png'), 'Resolution', 110); catch, end
end
end

% =====================================================================
function G = build()
B = @(nm, def) base_or(nm, def);
G.dir   = fileparts(mfilename('fullpath'));
np      = B('nav_prm', [35.1862095, 128.5665903, 9.0136e-6, 1.0979e-5]);
G.lat0  = np(1);   G.lon0 = np(2);   G.dLat = np(3);   G.dLon = np(4);
G.win   = B('gcs_window', 120);
G.scale = B('boat_scale', 1.0);
G.names = B('task_names', {});
G.nTask = numel(G.names);
G.D = zeros(8000, 22);  G.n = 0;  G.gps = zeros(8000, 2);  G.ng = 0;
G.tLast = -inf;  G.tRec = -inf;  G.saved = false;  G.w0 = tic;  G.t0 = 0;
crs = B('course', struct());
wp  = B('wp', zeros(0, 2));
hR  = B('hold_radius', 5.0);

old = findall(0, 'Type', 'figure', 'Tag', 'TP_gcs_tp');
delete(old);
scr = get(0, 'ScreenSize');
w = min(1500, scr(3) - 60);   h = min(880, scr(4) - 120);
G.fig = figure('Name', '텀프로젝트 GCS — 모니터링 전용', 'NumberTitle', 'off', 'Tag', 'TP_gcs_tp', ...
               'Color', 'w', 'Position', [max(scr(3) - w - 20, 10), 60, w, h]);

% --- 위성지도 --------------------------------------------------------------
G.gx = geoaxes(G.fig, 'Position', [0.060 0.300 0.460 0.650]);
G.basemap = 'none';
for b = {B('basemap_name', 'satellite'), 'satellite', 'topographic', 'none'}
    try, geobasemap(G.gx, b{1});  drawnow;  G.basemap = b{1};  break;  catch, end
end
hold(G.gx, 'on');
geolimits(G.gx, G.lat0 + [-75 36]*G.dLat, G.lon0 + [-82 14]*G.dLon);
G.gx.LatitudeLabel.String = '';   G.gx.LongitudeLabel.String = '';

%  코스 — 장애물 (TP_course) · 가상경계선 · 베이 · 웨이포인트 · 위치유지 링
try
    C = TP_course();
    col = containers.Map({'1r','1g','2','3r','3g','3y','4','5','6r','6g'}, ...
        {[1 .2 .2], [.2 .9 .3], [1 .6 .1], [1 .2 .2], [.2 .9 .3], [1 .9 .1], [.85 .85 .85], [.6 .6 .6], [1 .2 .2], [.2 .9 .3]});
    th = linspace(0, 2*pi, 25);
    for i = 1:size(C.circ, 1)
        c = C.circ(i, :);  nm = C.cnames{i};  key = num2str(c(4));
        if any(c(4) == [1 6]), key = [key, ternary(contains(nm, 'red'), 'r', 'g')]; end
        if c(4) == 3, key = ['3', nm(8)]; end
        if ~isKey(col, key), key = '4'; end
        [la, lo] = ll(G, c(1) + c(3)*cos(th), c(2) + c(3)*sin(th));
        geoplot(G.gx, la, lo, '-', 'Color', col(key), 'LineWidth', 1.5);
    end
    for i = 1:size(C.rect, 1)
        r = C.rect(i, :);  a = r(5);
        [la, lo] = ll(G, r(1) + r(3)*[-1 1]*cos(a), r(2) + r(3)*[-1 1]*sin(a));
        geoplot(G.gx, la, lo, '-', 'Color', [.85 .85 .85], 'LineWidth', 3);
    end
catch
end
if isfield(crs, 'obs_box')
    bx = crs.obs_box;                            % [북 범위; 동 범위]
    [la, lo] = ll(G, bx(1, [1 2 2 1 1]), bx(2, [1 1 2 2 1]));
    geoplot(G.gx, la, lo, '--', 'Color', [1 1 1], 'LineWidth', 1.2);
end
if isfield(crs, 'bays_e')
    [la, lo] = ll(G, crs.dock_in*ones(1, 3), crs.bays_e);
    geoplot(G.gx, la, lo, 's', 'Color', [.3 .8 1], 'MarkerSize', 9, 'LineWidth', 1.5);
end
%  예상 항적 — 요구조건 1 장 그림과 같은 꼴 (파랑 점선 · 구간 번호 ①~⑦)
%  게이트 · WP1 · 도크 들어갔다 나옴 · 부표 셋을 한 바퀴씩 · WP2 · 장애물 구간 지그재그 · 종료 게이트
if ~isempty(wp)
    P = plan_path(B, crs, wp);
    [la, lo] = ll(G, P(:, 1), P(:, 2));
    geoplot(G.gx, la, lo, '--', 'Color', [.35 .6 1], 'LineWidth', 1.5);
    lab = {[-14 4], wp(8,:) + [1 4], [B('dock_n', 26.15) - 6, 5], [], wp(11,:) + [2 4], [-28 -44], [-39 -74]};
    if isfield(crs, 'green') && isfield(crs, 'yellow'), lab{4} = (crs.green + crs.yellow)/2 + [0 4]; end
    for k = 1:7
        if isempty(lab{k}), continue; end
        [la, lo] = ll(G, lab{k}(1), lab{k}(2));
        text(G.gx, la, lo, sprintf('%d', k), 'Color', 'w', 'FontWeight', 'bold', 'FontSize', 10, ...
             'HorizontalAlignment', 'center', 'BackgroundColor', [.15 .3 .85], 'Margin', 1);
    end
end
th = linspace(0, 2*pi, 61);
for f = {'wp1', 'wp2'}
    if isfield(crs, f{1})
        p = crs.(f{1});
        [la, lo] = ll(G, p(1) + hR*cos(th), p(2) + hR*sin(th));
        geoplot(G.gx, la, lo, '-', 'Color', [1 .6 .15], 'LineWidth', 1.4);
    end
end
G.hTrail = geoplot(G.gx, NaN, NaN, '-', 'Color', [1 .92 .1], 'LineWidth', 2.0);
G.hHull  = geoplot(G.gx, NaN, NaN, '-', 'Color', [.1 .95 1], 'LineWidth', 2.2);
G.hHead  = geoplot(G.gx, NaN, NaN, '-', 'Color', [1 .2 .2], 'LineWidth', 2.0);
G.hRef   = geoplot(G.gx, NaN, NaN, 'x', 'Color', [1 .4 1], 'MarkerSize', 10, 'LineWidth', 2);
title(G.gx, '파랑 점선 예상 항적 (①~⑦ 구간) · 노랑 GPS 항적 · 하늘색 선체 · 빨강 선수 · 분홍 × 위치 지령 · 흰 점선 가상경계선', 'FontSize', 10);

% --- 오른쪽 그래프 넷 — 지령 대비 실제 (D4~D7) ------------------------------
x0 = 0.585;  wd = 0.395;  ht = 0.170;  yb = [0.775 0.545 0.315 0.075];
ttl = {'D4 선수각 [deg]  \psi_{ref} vs \psi', 'D5 전진속도 u [m/s]  u_{cmd} vs u', ...
       'D6 횡속도 v [m/s]  v_{cmd} vs v', 'D7 위치 [m]  북 x_{ref} vs x · 동 y_{ref} vs y'};
for k = 1:4
    G.ax(k) = axes('Parent', G.fig, 'Position', [x0 yb(k) wd ht]); %#ok<LAXES>
    hold(G.ax(k), 'on');  grid(G.ax(k), 'on');  box(G.ax(k), 'on');
    title(G.ax(k), ttl{k}, 'FontSize', 10);
end
xlabel(G.ax(4), '모델 시각 [s]');
cR = [0.86 0.08 0.08];  cK = [0.15 0.15 0.15];
G.hPr = plot(G.ax(1), NaN, NaN, '--', 'Color', cK, 'LineWidth', 1.2);
G.hP  = plot(G.ax(1), NaN, NaN, '-',  'Color', cR, 'LineWidth', 1.4);
G.hUc = plot(G.ax(2), NaN, NaN, '--', 'Color', cK, 'LineWidth', 1.2);
G.hU  = plot(G.ax(2), NaN, NaN, '-',  'Color', cR, 'LineWidth', 1.4);
G.hVc = plot(G.ax(3), NaN, NaN, '--', 'Color', cK, 'LineWidth', 1.2);
G.hV  = plot(G.ax(3), NaN, NaN, '-',  'Color', cR, 'LineWidth', 1.4);
G.hXr = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.11 0.31 0.85], 'LineWidth', 1.1);
G.hX  = plot(G.ax(4), NaN, NaN, '-',  'Color', [0.11 0.31 0.85], 'LineWidth', 1.5);
G.hYr = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.05 0.58 0.53], 'LineWidth', 1.1);
G.hY  = plot(G.ax(4), NaN, NaN, '-',  'Color', [0.05 0.58 0.53], 'LineWidth', 1.5);
legend(G.ax(1), {'\psi_{ref}', '\psi'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(2), {'u_{cmd}', 'u'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(3), {'v_{cmd}', 'v'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(4), {'x_{ref}', 'x 북', 'y_{ref}', 'y 동'}, 'Location', 'northwest', 'FontSize', 8, 'NumColumns', 2);
set(G.ax(1), 'YLim', [-200 200], 'YTick', -180:90:180);

% --- 글상자 — 현재 모드 (D3) · 현재값 ------------------------------------------
axT = axes('Parent', G.fig, 'Position', [0.015 0.012 0.545 0.235], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [0.97 0.98 1.00], ...
           'XColor', [0.80 0.84 0.88], 'YColor', [0.80 0.84 0.88]);
G.mode = text(axT, 0.015, 0.95, 'Simulink 에서 Run 을 누르면 값이 들어온다', 'FontName', 'Malgun Gothic', ...
              'FontSize', 15, 'FontWeight', 'bold', 'Color', [0.49 0.23 0.75], 'Interpreter', 'none', ...
              'VerticalAlignment', 'top');
G.txt  = text(axT, 0.015, 0.70, '', 'FontName', 'Malgun Gothic', 'FontSize', 10, 'Interpreter', 'none', ...
              'VerticalAlignment', 'top');
G.txt2 = text(axT, 0.53, 0.70, '', 'FontName', 'Malgun Gothic', 'FontSize', 10, 'Interpreter', 'none', ...
              'VerticalAlignment', 'top');
drawnow
end

% =====================================================================
function draw(G, v, t)
D = G.D(1:G.n, :);  tv = D(:, 1);

%  지도 — GPS 위경도를 그대로 (D1) · 선체 모양을 선수각으로 (D2)
if G.ng > 0, set(G.hTrail, 'LatitudeData', G.gps(1:G.ng, 1), 'LongitudeData', G.gps(1:G.ng, 2)); end
L = 2.45*G.scale;   Bh = 1.23*G.scale;            % WAM-V 반길이 · 반폭
bx = L *[-1 -1  0.45  1  0.45 -1];
by = Bh*[ 1 -1 -1     0  1     1];
c = cos(v(3));  s = sin(v(3));
[hla, hlo] = ll(G, v(1) + bx*c - by*s, v(2) + bx*s + by*c);
set(G.hHull, 'LatitudeData', hla, 'LongitudeData', hlo);
[dla, dlo] = ll(G, v(1) + [0 3*L]*c, v(2) + [0 3*L]*s);
set(G.hHead, 'LatitudeData', dla, 'LongitudeData', dlo);
md = round(v(13));
if any(md == [3 4]), [rla, rlo] = ll(G, v(10), v(11)); else, rla = NaN; rlo = NaN; end
set(G.hRef, 'LatitudeData', rla, 'LongitudeData', rlo);

%  그래프 — 최근 gcs_window 초
i0 = find(tv >= t - G.win, 1);  if isempty(i0), i0 = 1; end
T = tv(i0:end);  E = D(i0:end, :);
wrapd = @(a) cut(atan2(sin(a), cos(a))*180/pi);
set(G.hPr, 'XData', T, 'YData', wrapd(E(:, 8)));   set(G.hP, 'XData', T, 'YData', wrapd(E(:, 4)));
set(G.hUc, 'XData', T, 'YData', E(:, 9));          set(G.hU, 'XData', T, 'YData', E(:, 5));
set(G.hVc, 'XData', T, 'YData', E(:, 10));         set(G.hV, 'XData', T, 'YData', E(:, 6));
set(G.hXr, 'XData', T, 'YData', E(:, 11));         set(G.hX, 'XData', T, 'YData', E(:, 2));
set(G.hYr, 'XData', T, 'YData', E(:, 12));         set(G.hY, 'XData', T, 'YData', E(:, 3));
te = 20*ceil(max(t, 1)/20);  xl = [max(0, te - G.win), te];
if ~isequal(get(G.ax(1), 'XLim'), xl), set(G.ax, 'XLim', xl); end
pad_y(G.ax(2), E(:, [5 9]), 0.5);
pad_y(G.ax(3), E(:, [6 10]), 0.25);
pad_y(G.ax(4), E(:, [2 3 11 12]), 20);

%  현재 모드 — Stateflow 차트 MissionFSM 의 세 영역 (D3)
tk = round(v(12));
if tk >= 1 && tk <= numel(G.names), sn = G.names{tk}; else, sn = 'Start'; end
mn = {'대기', 'LOS', '선회 (벡터필드)', '위치유지', '접안', 'LOS + 라이다 회피'};
mstr = '?';  if md >= 0 && md <= 5, mstr = mn{md + 1}; end
if md == 5 && v(21) > 0.5, mstr = [mstr ' (회피 경로 사용 중)']; end
bayS = {'Look', 'Locked', 'Fallback'};
if v(15) > 0.5, bs = bayS{round(v(15)) + 1}; elseif tk >= 2, bs = 'Look'; else, bs = 'Wait'; end
bn = {'서 파랑 네모', '가운데 초록 원', '동 빨강 세모'};  bk = round(v(14));
bstr = '';  if bk >= 1 && bk <= 3, bstr = sprintf('베이 %d %s', bk, bn{bk}); end
if v(17) > 0.5, ts = ternary(round(v(17)) == 1, 'Locked', 'Fallback'); elseif md == 2, ts = 'Look'; else, ts = 'Idle'; end
tstr = '';  if v(16) > 0.5, tstr = '시계 (우현)'; elseif v(16) < -0.5, tstr = '반시계 (좌현)'; end
set(G.mode, 'String', sprintf('구간 %d/%d  %s   ·   모드 %d %s', tk, G.nTask, sn, md, mstr));

wall = toc(G.w0);  pace = (t - G.t0)/max(wall, eps);
psd = atan2(sin(v(3)), cos(v(3)))*180/pi;
gl = '—';  if G.ng > 0, gl = sprintf('%.7f° N   %.7f° E', G.gps(G.ng, 1), G.gps(G.ng, 2)); end
set(G.txt, 'String', { ...
    sprintf('Stateflow  Mission = %s', sn), ...
    sprintf('           BayPick = %s  %s', bs, bstr), ...
    sprintf('           TurnPick = %s  %s', ts, tstr), ...
    '', ...
    sprintf('모델 %.1f s · 벽시계 %.1f s · 속도비 %.2f', t, wall, pace), ...
    '모니터링 전용 — 이 창은 지령을 내지 않음'});
set(G.txt2, 'String', { ...
    sprintf('GPS  %s', gl), ...
    sprintf('항법  북 %+7.2f m   동 %+7.2f m', v(1), v(2)), ...
    sprintf('선수각 %+6.1f°  (지령 %+6.1f°)', psd, atan2(sin(v(7)), cos(v(7)))*180/pi), ...
    sprintf('u %+5.2f (지령 %+5.2f) m/s', v(4), v(8)), ...
    sprintf('v %+5.2f (지령 %+5.2f) m/s', v(5), v(9)), ...
    sprintf('요레이트 %+5.1f °/s', v(6)*180/pi)});
end

% =====================================================================
function [lat, lon] = ll(G, x_n, y_n)
%LL  월드 원점 기준 북 · 동 [m] -> 위도 · 경도 (setup 의 nav_prm 과 같은 국소 접평면)
lat = G.lat0 + x_n*G.dLat;
lon = G.lon0 + y_n*G.dLon;
end

function a = cut(a)
%CUT  ±180 을 건너뛰는 자리에서 선을 끊음 (이으면 세로줄이 화면을 가로지름)
a(find(abs(diff(a)) > 180) + 1) = NaN;
end

function pad_y(ax, D, step)
lo = min(D(:));   hi = max(D(:));
if ~isfinite(lo) || ~isfinite(hi), return; end
yl = [step*floor((lo - 0.05*step)/step), step*ceil((hi + 0.05*step)/step)];
if yl(2) <= yl(1), yl(2) = yl(1) + step; end
if ~isequal(get(ax, 'YLim'), yl), set(ax, 'YLim', yl); end
end

function val = base_or(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end
catch
end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end

% =====================================================================
function warm(G)
% 녹화할 때 — 첫 getframe · 폴더 만들기 · JPEG 쓰기를 Run 전에 한 번 해 둠
% 첫 장을 주행 중에 뜨면 MATLAB 이 몇 초 멈추고, 그동안 가제보는 실시간으로 흘러
% 막 풀린 배가 첫 추력 지령 그대로 돌아 버림 (2026-12-15: 1 번 게이트 빨강 부표에 걸림)
rec = getappdata(0, 'TP_rec');
if ~isstruct(rec), return; end
if ~isfolder(rec.dir), mkdir(rec.dir); end
drawnow;
fr = getframe(G.fig);
f = fullfile(rec.dir, 'warm.jpg');
imwrite(fr.cdata, f, 'Quality', 90);  delete(f);
end

% =====================================================================
function P = plan_path(B, crs, wp)
% 예상 항적 [북 동] — setup 의 웨이포인트 · 유지점 · 선회표 · 장애물 사이 길을 임무 순서대로 이음
%   그림용일 뿐 제어에는 쓰지 않음 (장애물 구간은 가제보에서 라이다 계획기가 실제 길을 정함)
P = wp(1:9, :);                                            % 출발 · 게이트 여섯 · WP1 · 도킹으로
kt = [];  if isfield(crs, 'bay_names'), kt = find(strcmp(crs.bay_names, B('dock_target', '')), 1); end
be = 0;  if ~isempty(kt) && isfield(crs, 'bays_e'), be = crs.bays_e(kt); end
dn = B('dock_n', 26.15);  an = dn - B('L_app', 10);
P = [P; an be; dn be; an be; wp(10, :)];                   % 도크 베이 안으로 들어갔다 나옴
L = B('loiter_tab', zeros(0, 7));
for k = 1:size(L, 1)                                       % 부표 셋 — 들어선 쪽에서 한 바퀴
    c = L(k, 1:2);  r = L(k, 3);  sg = sign(L(k, 4));  if sg == 0, sg = 1; end
    a0 = atan2(P(end, 2) - c(2), P(end, 1) - c(1));
    a  = a0 + sg*linspace(0, 2*pi, 49)';
    P  = [P; c(1) + r*cos(a), c(2) + r*sin(a)];            %#ok<AGROW>
end
P = [P; wp(11:12, :); B('obs_ref', zeros(0, 2)); wp(13:end, :)];
end

