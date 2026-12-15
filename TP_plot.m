function TP_plot(out, R, tag)
% TP_PLOT  항적 지도 한 장 + 지령 대비 실제 시계열 한 장 -> results/TP_<tag>_map.png · _ts.png
here = fileparts(mfilename('fullpath'));
res = fullfile(here, 'results');  if ~exist(res, 'dir'), mkdir(res); end
names = evalin('base', 'task_names');  C = evalin('base', 'C');                 % setup 13 절
g = @(n) squeeze(out.(['log_' n]).Data);
t = out.log_task.Time(:);  task = g('task');  N = g('x_n');  E = g('y_n');
k1 = find(task >= 1, 1);  w = k1:numel(t);  t0 = t(k1);

%% 1. 지도
f = figure('Visible','off', 'Position',[0 0 1300 1000]);  hold on; axis equal; grid on
a = linspace(0, 2*pi, 40);
for i = 1:size(C.circ,1)
    c = C.circ(i,:);  col = [.5 .5 .5];
    if contains(C.cnames{i}, 'red'), col = [.85 .1 .1]; elseif contains(C.cnames{i}, 'green'), col = [.1 .6 .1];
    elseif contains(C.cnames{i}, 'yellow'), col = [.9 .75 0]; elseif contains(C.cnames{i}, 'wp'), col = [.95 .45 .1]; end
    fill(c(2) + c(3)*cos(a), c(1) + c(3)*sin(a), col, 'EdgeColor','none');
end
for i = 1:size(C.rect,1)
    r = C.rect(i,:);  aN = cos(r(5));  aE = sin(r(5));
    cx = [-1 1 1 -1]*r(3);  cy = [-1 -1 1 1]*r(4);
    fill(r(2) + cx*aE + cy*aN, r(1) + cx*aN - cy*aE, [.25 .3 .6], 'EdgeColor','none');
end
plot([-70 -30 -30 -70 -70], [-46 -46 -8 -8 -46], 'y--', 'LineWidth', 1);
plot(C.bays_e(1)*[1 1]+[0 0], [0 0], 'k.');
cm = lines(numel(names));
for j = 1:numel(names)
    s = task == j;
    if any(s), plot(E(s), N(s), '.', 'Color', cm(j,:), 'MarkerSize', 4); end
end
for j = 1:numel(names)
    k = find(task == j, 1);
    if ~isempty(k), text(E(k)+0.8, N(k), sprintf('%d', j), 'FontSize', 8, 'Color', cm(j,:)); end
end
wpN = evalin('base','wp_north');  wpE = evalin('base','wp_east');
plot(wpE, wpN, 'k+', 'MarkerSize', 6);
xlabel('동 [m]'); ylabel('북 [m]');
title(sprintf('%s — 완주 %d · %.1f s · 접촉 %d · A %d / B %d', tag, R.finished, R.t_finish, ...
      R.contacts, R.score.A, R.score.B), 'Interpreter','none');
lg = cellfun(@(s, k) sprintf('%d %s', k, s), names, num2cell(1:numel(names)), 'UniformOutput', false);
h = gobjects(numel(names),1);
for j = 1:numel(names), h(j) = plot(nan, nan, '.', 'Color', cm(j,:), 'MarkerSize', 14); end
legend(h, lg, 'Location','eastoutside', 'Interpreter','none');
xlim([-80 20]); ylim([-50 35]);
exportgraphics(f, fullfile(res, ['TP_' tag '_map.png']), 'Resolution', 110);  close(f);

%% 2. 시계열 — D4~D7 과 같은 넷 + 구간
f = figure('Visible','off', 'Position',[0 0 1300 1100]);
tt = t(w) - t0;
subplot(5,1,1); plot(tt, task(w), 'k'); ylabel('task'); grid on; title('Stateflow 구간');
pr = g('psi_ref');  ps = g('psi');
subplot(5,1,2); plot(tt, rad2deg(wrapd(pr(w))), 'r', tt, rad2deg(wrapd(ps(w))), 'b');
ylabel('\psi [deg]'); grid on; legend('\psi_{ref}','\psi'); title(sprintf('D4 RMS %.2f°', R.D4_psi_rms));
subplot(5,1,3); u = g('u'); uc = g('u_cmd'); plot(tt, uc(w), 'r', tt, u(w), 'b'); ylabel('u [m/s]'); grid on;
legend('u_{cmd}','u'); title(sprintf('D5 RMS %.3f m/s', R.D5_u_rms));
subplot(5,1,4); v = g('v'); vc = g('v_cmd'); plot(tt, vc(w), 'r', tt, v(w), 'b'); ylabel('v [m/s]'); grid on;
legend('v_{cmd}','v'); title(sprintf('D6 옆걸음 RMS %.3f m/s', R.D6_v_rms));
subplot(5,1,5); xr = g('x_ref'); yr = g('y_ref');
plot(tt, xr(w), 'r', tt, N(w), 'b', tt, yr(w), 'm', tt, E(w), 'c'); ylabel('[m]'); grid on;
legend('x_{ref}','x','y_{ref}','y'); xlabel('t [s]'); title(sprintf('D7 위치유지 RMS %.2f m', R.D7_xy_rms));
exportgraphics(f, fullfile(res, ['TP_' tag '_ts.png']), 'Resolution', 100);  close(f);
end

function x = wrapd(x)
x = atan2(sin(x), cos(x));
end
