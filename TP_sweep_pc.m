% TP_sweep_pc — 선회 p_c 와 속력 조합을 오프라인으로 비교 (튜닝 기록용)
here = fileparts(mfilename('fullpath')); cd(here);
setup;
task_tab(1,2) = 1.2;  task_tab([7 11],2) = 1.5;  task_tab(8:10,2) = 1.0;  task_tab(13:14,2) = 1.0;
names = task_names;
for pc = [0.3 0.4 0.5]
    loiter_tab(:,4) = sign(loiter_tab(:,4)) * pc;
    out = sim('TP_0_offline');
    R = TP_judge(out);
    g = @(n) squeeze(out.(['log_' n]).Data);
    task = g('task'); e = abs(atan2(sin(g('psi_ref')-g('psi')), cos(g('psi_ref')-g('psi'))))*180/pi;
    t = out.log_task.Time;  rl = [];
    for j = 8:10
        s = task == j; ts = t(s); ss = s & t > ts(1) + 15;     % 원에 붙은 뒤
        rl(end+1) = sqrt(mean(e(ss).^2)); %#ok<SAGROW>
    end
    fprintf('pc %.2f | 시간 %.1f s | 접촉 %d | A %d B %d | D4 %.2f | 선회 헤딩 RMS(15 s 뒤) %s | 최근접 %s | 누적 %s\n', ...
        pc, R.t_finish, R.contacts, R.score.A, R.score.B, R.D4_psi_rms, sprintf('%.1f ', rl), ...
        sprintf('%.2f ', [R.search.rmin]), sprintf('%+.0f ', [R.search.sweep]));
end
