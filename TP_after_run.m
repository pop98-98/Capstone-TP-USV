function TP_after_run(tm, tag)
% TP_AFTER_RUN  Simulink 에서 Run 으로 돌린 뒤 판정 · 보고서 · 그림 (채점자가 모델을 열고 Run 만 누를 때)
%   모델의 StopFcn 이 타이머로 2 초 뒤에 부른다 — 그때쯤 base 에 out 이 생김
%   run 파일(TP_offline_run · TP_vrx_run)로 돌릴 때는 tp_in_runfile 이 켜져 있어 부르지 않음
if ~isempty(tm) && isvalid(tm), stop(tm); delete(tm); end
if ~evalin('base', 'exist(''out'',''var'')'), warning('TP:after', 'base 에 out 이 없다 — 판정 생략'); return; end
out = evalin('base', 'out');
if ~isprop(out, 'log_task') && ~any(strcmp(out.who, 'log_task')), return; end
R = TP_judge(out);
TP_report(R, tag);
TP_plot(out, R, tag);
assignin('base', ['R_' tag], R);
fprintf('판정 끝 — results/TP_%s_report.md · TP_%s_map.png · TP_%s_ts.png\n', tag, tag, tag);
end
