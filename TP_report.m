function txt = TP_report(R, tag)
% TP_REPORT  판정 결과를 표로 찍고 results/TP_<tag>_report.md 에 쓴다
names = evalin('base', 'task_names');
L = {};
L{end+1} = sprintf('# 텀프로젝트 종합임무 — %s (%s)', tag, char(datetime('now','Format','yyyy-MM-dd HH:mm')));
L{end+1} = '';
L{end+1} = sprintf('- 완주 %d · 소요 %.1f s · 접촉 %d 회 (%s) · 선체 최소 여유 %.2f m', ...
    R.finished, R.t_finish, R.contacts, strjoin(R.contact_with, ' '), R.min_clear);
L{end+1} = sprintf('- 상태 전이 순서가 임무 사슬과 같음 %d', R.order_ok);
L{end+1} = '';
L{end+1} = '| 항목 | 결과 | 숫자 |';
L{end+1} = '|---|---|---|';
L{end+1} = sprintf('| A1 항로추종 | %d / 6 | 중심 오차 %s m · 카메라 조향 %.0f %% (종료 게이트 %.0f %%) |', R.gates_pass, strtrim(sprintf('%+.2f ', R.gate_err)), 100*R.cam_gates, 100*R.cam_exit);
for h = R.hold
    L{end+1} = sprintf('| %s | 링 %d · 정지 5 s %d | 최장 정지 %.1f s · 위치 RMS %.2f m |', h.name, h.ring, h.stop5, h.best_s, h.rms); %#ok<AGROW>
end
d = R.dock;
hw = {'카메라 확정','대체(못 찾음)'};  bn = {'서 파랑 네모','가운데 초록 원','동 빨강 세모'};
if isfinite(d.sel_k) && d.lock > 0.5, how = sprintf('%s %.1f s', hw{round(d.lock)}, d.lock_t); else, how = '없음'; end
L{end+1} = sprintf('| A4 도킹 | 선택 %d · 베이 안 %d · 정지 %d | 지정 %s · 고른 베이 %d (%s) · 끝 (북 %.2f, 동 %.2f) %.1f° |', ...
    d.select_ok, d.inside, d.stopped, bn{d.true_k}, d.sel_k, how, d.end(1), d.end(2), d.end(3));
L{end+1} = sprintf('| B3 옆걸음 | [%d %d %d] | 자세오차 최대 %.2f° · 최대 \\|u\\| %.3f m/s · \\|v\\|>0.3 %.1f s (옆걸음 %.1f s) |', ...
    d.B3, d.epsi_max, d.u_max, d.v03_s, d.sway_s);
for q = R.search
    if q.lock == 1, src = sprintf('카메라 색으로 %.1f s 에 확정', q.lock_t); elseif q.lock == 2, src = '대체(표 부호)'; else, src = '—'; end
    L{end+1} = sprintf('| %s | 방향 일치 %d | 누적 %+.0f° · 최근접 %.2f m · 방향 %s |', q.name, q.dir_ok, q.sweep, q.rmin, src); %#ok<AGROW>
end
o = R.obs;
L{end+1} = sprintf('| A6 장애물 | 경계 안 %d · 종료 게이트 %d | 경계 최소 여유 %.2f m · 종료 북 %.2f · 구간 선체 여유 %.2f m · 회피 켜짐 %.1f s |', ...
    o.in_box, o.exit_ok, o.box_margin, o.exit_N, o.min_clear, o.oa_s);
L{end+1} = sprintf('| D4 헤딩 | 정상상태 RMS %.2f° (전체 %.2f° · 기준 모델 앞 날 지령 대비 %.2f°) | 기준 5° — 정상상태는 구간 전환 10 s · 웨이포인트 전환 3 s 뒤부터 |', R.D4_psi_rms_ss, R.D4_psi_rms, R.D4_raw_ss);
L{end+1} = sprintf('| D5 전진속도 | RMS %.3f m/s | 기준 0.2 |', R.D5_u_rms);
L{end+1} = sprintf('| D6 횡속도 | RMS %.3f m/s | 기준 0.15 (옆걸음 구간) |', R.D6_v_rms);
L{end+1} = sprintf('| D7 위치 | RMS %.2f m | 기준 1.0 (위치유지 구간) |', R.D7_xy_rms);
L{end+1} = sprintf('| 항법 (GPS·IMU 대 참값) | 위치 RMS %.2f m (최대 %.2f) · 선수각 RMS %.2f° · 속도 RMS %.3f m/s | 제어는 GPS·IMU 항법, 판정은 참값 |', R.nav_pos_rms, R.nav_pos_max, R.nav_psi_rms, R.nav_vel_rms);
s = R.score;
L{end+1} = '';
L{end+1} = sprintf('- 주행 점수 — A %d / 40 (A1 %d · A2+A3 %d · A4 %d · A5 %d · A6 %d) · B %d / 20 (B1 %d · B2 %d · B3 %d · B4 %d)', ...
    s.A, s.A1, s.A2A3, s.A4, s.A5, s.A6, s.B, s.B1, s.B2, s.B3, s.B4);
L{end+1} = '';
L{end+1} = '## 상태 전이 기록';
L{end+1} = '| t [s] | task | 상태 |';  L{end+1} = '|---|---|---|';
for i = 1:height(R.log)
    k = R.log.task(i);
    if k >= 1 && k <= numel(names), nm = names{k}; else, nm = 'Start'; end
    L{end+1} = sprintf('| %.1f | %d | %s |', R.log.t_s(i), k, nm); %#ok<AGROW>
end
txt = strjoin(L, newline);
here = fileparts(mfilename('fullpath'));  res = fullfile(here, 'results');
if ~exist(res, 'dir'), mkdir(res); end
fid = fopen(fullfile(res, ['TP_' tag '_report.md']), 'w', 'n', 'UTF-8');  fprintf(fid, '%s\n', txt);  fclose(fid);
fprintf('%s\n', txt);
end
