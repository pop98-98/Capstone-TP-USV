function TP_diag(out)
% TP_DIAG  접촉 시각 · 구간별 헤딩 오차 — 튜닝용
names = evalin('base','task_names');  C = evalin('base', 'C');                 % setup 13 절
g = @(n) squeeze(out.(['log_' n]).Data);
t = out.log_task.Time(:); task = g('task'); N = g('x_n'); E = g('y_n'); psi = g('psi'); psr = g('psi_ref');
ssa = @(a) atan2(sin(a), cos(a));
fprintf('구간별 |psi_ref - psi| — RMS / 최대 [deg]\n');
for j = 1:numel(names)
    s = task == j; if ~any(s), continue; end
    e = abs(ssa(psr(s) - psi(s)))*180/pi;
    fprintf('  %2d %-14s RMS %6.2f  최대 %6.1f   %.1f s\n', j, names{j}, sqrt(mean(e.^2)), max(e), sum(s)*0.05);
end
R = TP_judge(out);
k = find(diff([0; R.clear < 0]) == 1);
fprintf('접촉 %d 회\n', numel(k));
kk = find(task >= 1, 1):4:numel(t);
for i = k'
    j = kk(i);
    fprintf('  t %.1f  task %d  (%.2f, %.2f) psi %.0f\n', t(j), task(j), N(j), E(j), psi(j)*180/pi);
end
[~, i] = min(R.clear(task(kk) == find(strcmp(names,'Obstacle')) | task(kk) == find(strcmp(names,'ExitGate'))) );
s12 = find(task(kk) == find(strcmp(names,'Obstacle')) | task(kk) == find(strcmp(names,'ExitGate'))); j = kk(s12(i));
fprintf('장애물 구간 최소 여유 %.2f m at (%.2f, %.2f) t %.1f\n', R.obs.min_clear, N(j), E(j), t(j));
end
