%% TP_offline_run — 오프라인 쌍둥이로 전 구간을 한 번에 (가제보 불필요)
%   >> setup          % 한 번 — 변수 · 기하 · 모델 · 실행 설정 (in_off)
%   >> TP_offline_run    % 여러 번 — sim -> 판정 -> 보고서 · 그림
%   setup 을 안 돌렸으면 여기서 한 번 부른다
if ~exist('tp_ready', 'var') || ~tp_ready, setup; end
tp_in_runfile = true;                % 모델 StopFcn 의 자동 판정을 건너뜀 (여기서 판정)
out   = sim(in_off);
tp_in_runfile = false;
R_off = TP_judge(out);
TP_report(R_off, 'offline');
TP_plot(out, R_off, 'offline');
save(fullfile(tp_results, 'TP_offline.mat'), 'R_off');
