function T = TP_trials(trial_dir)
% TP_TRIALS  반복 시행 집계표 (8-1 의 11 번) — results/trials/t*/ 의 판정을 모아 표 하나로
%
%   시행 모으기 (WSL, 한 번에 한 시행 — 각 시행은 가제보를 새로 띄움)
%     bash run_all.sh ; bash release.sh ; bash tools/run_trials.sh 5   (또는 시행마다 새로: TRIAL=$k bash run_all.sh --matlab)
%   >> TP_trials          % results/TP_trials.md · TP_trials.mat
%
%   구간 일곱 (요구조건 1 장의 임무 사슬)
%     1 항로추종(게이트 여섯)  2 WP1 위치유지  3 도킹 (도크 앞 ~ 나와서 서향까지)
%     4 탐색 (빨강 가는 길 ~ 노랑)  5 WP2 위치유지 (가는 길 포함)  6 장애물 구간  7 종료 게이트
%   각 구간의 "끝 시각" = 다음 구간 상태에 든 시각 (출발 0 s 기준, 모델 시간)
%   접촉 = 선체 둘레 점이 장애물 안으로 든 사건 (TP_judge, 0.2 s 마다) — 구간별로 나눔
%          + 가제보 /vrx/contacts 기록 (results/trials/t*/contacts.txt) 의 건수를 따로 적음

here = fileparts(mfilename('fullpath'));
if nargin < 1, trial_dir = fullfile(here, 'results', 'trials'); end
d = dir(fullfile(trial_dir, 't*'));  d = d([d.isdir]);
[~, o] = sort(cellfun(@(s) sscanf(s, 't%d'), {d.name}));  d = d(o);
assert(~isempty(d), '시행 기록이 없다 — %s', trial_dir);

tn  = evalin('base', 'task_names');
sec = {'항로추종', 'WP1 유지', '도킹', '탐색', 'WP2 유지', '장애물', '종료 게이트'};
first = {'Gates', 'WP1_Hold', 'ToDock', 'ToRed', 'ToWP2', 'Obstacle', 'ExitGate'};
sid = zeros(1, numel(tn));
for s = 1:7, sid(find(strcmp(tn, first{s})):end) = s; end
sid(strcmp(tn, 'Finish')) = 8;

rows = {};
for k = 1:numel(d)
    S = load(fullfile(trial_dir, d(k).name, 'TP_vrx.mat'), 'R');  R = S.R;
    n = sscanf(d(k).name, 't%d');
    % 구간 끝 시각
    lg = R.log;  tend = nan(1, 7);
    for s = 1:7
        j = find(sid(lg.task) > s, 1);
        if ~isempty(j), tend(s) = lg.t_s(j); end
    end
    % 구간 성공
    sc = R.score;
    okh = arrayfun(@(h) h.ring && h.stop5, R.hold);
    ok = [sc.A1 == 6, okh(1), sc.A4 == 8, sc.A5 == 9, okh(end), R.obs.in_box && R.contacts == 0, R.obs.exit_ok && R.finished];
    % 구간별 접촉
    ev = R.clear_t(find(diff([0; R.clear(:) < 0]) == 1));
    cs = zeros(1, 7);
    for e = ev(:)'
        s = find([tend inf] >= e, 1);  cs(min(s, 7)) = cs(min(s, 7)) + 1;
    end
    gz = gz_contacts(fullfile(trial_dir, d(k).name, 'contacts.txt'));
    rows(end+1, :) = {n, tend, ok, cs, gz, R.finished, R.t_finish, sc.A, sc.B, R.min_clear, R};   %#ok<AGROW>
end

%% 표
f = fullfile(here, 'results', 'TP_trials.md');
fid = fopen(f, 'w', 'n', 'UTF-8');
fprintf(fid, '# 반복 시행 집계표 — VRX %d 회 (%s)\n\n', size(rows, 1), datestr(now, 'yyyy-mm-dd HH:MM'));
fprintf(fid, '- 가제보 (`run_haeyang.sh lite gui`) · 인지 노드 넷을 한 번 띄우고 배를 푼 채 시행마다 배를 출발선에 놓고 한 번에 끝까지 돌림 (`bash tools/run_trials.sh 5`). 시행 중 개입 · 끊어 돌린 시행 없음\n');
fprintf(fid, '- 시각은 출발 0 s 기준 **그 구간이 끝난 모델 시각 [s]**. ○ 성공 · × 실패. 괄호 안은 그 구간의 접촉 수\n');
fprintf(fid, '- 판정은 가제보의 참값 오도메트리로 (`TP_judge.m`). 가제보 접촉은 `/vrx/contacts` 에 배가 든 건수\n\n');
fprintf(fid, '| 시행 |');  for s = 1:7, fprintf(fid, ' %d %s |', s, sec{s}); end
fprintf(fid, ' 완주 | 총 시간 [s] | 접촉 (판정 · 가제보) | 최소 여유 [m] | A / 40 | B / 20 |\n|---|');
fprintf(fid, '%s', repmat('---|', 1, 13));  fprintf(fid, '\n');
for k = 1:size(rows, 1)
    [n, tend, ok, cs, gz, fin, tf, A, B, mc] = rows{k, 1:10};
    fprintf(fid, '| %d |', n);
    for s = 1:7
        fprintf(fid, ' %s %s%s |', mark(ok(s)), num(tend(s)), ternary(cs(s) > 0, sprintf(' (%d)', cs(s)), ''));
    end
    fprintf(fid, ' %s | %s | %d · %d | %.2f | %d | %d |\n', mark(fin), num(tf), sum(cs), gz, mc, A, B);
end
okm = cell2mat(rows(:, 3));  tm = cell2mat(rows(:, 2));  tf = [rows{:, 7}];
fprintf(fid, '| **성공률** |');
for s = 1:7, fprintf(fid, ' %d / %d · 평균 %s |', sum(okm(:, s)), size(okm, 1), num(mean(tm(:, s), 'omitnan'))); end
fprintf(fid, ' %d / %d | %.1f ± %.1f | | | | |\n\n', sum([rows{:, 6}]), size(rows, 1), mean(tf, 'omitnan'), std(tf, 'omitnan'));

fprintf(fid, '## 시행별 계측 (실시간 플롯 넷과 같은 값 · 4-D4~D7)\n\n');
fprintf(fid, '| 시행 | D4 헤딩 RMS [°] | D5 전진속도 RMS [m/s] | D6 횡속도 RMS [m/s] | D7 위치 RMS [m] | 도킹 베이 (카메라 확정) | 탐색 방향 확정 [s] | 장애물 구간 여유 [m] | RTF |\n|---|---|---|---|---|---|---|---|---|\n');
for k = 1:size(rows, 1)
    R = rows{k, 11};
    fprintf(fid, '| %d | %s | %s | %s | %s | %s | %s | %s | %.2f |\n', rows{k, 1}, ...
        num(getf(R, 'D4_psi_rms_ss'), '%.2f'), num(getf(R, 'D5_u_rms'), '%.3f'), num(getf(R, 'D6_v_rms'), '%.3f'), num(getf(R, 'D7_xy_rms'), '%.2f'), ...
        dock_txt(R), strjoin(arrayfun(@(q) num(q.lock_t, '%.1f'), R.search, 'uni', 0), ' · '), num(getf(R.obs, 'min_clear'), '%.2f'), getf(R, 'RTF'));
end
fclose(fid);
T = rows;  if nargout == 0, clear T; end
save(fullfile(here, 'results', 'TP_trials.mat'), 'rows', 'sec');
fprintf('집계표 : %s (%d 회)\n', f, size(rows, 1));
type(f);
end

% =====================================================================
function n = gz_contacts(f)
n = 0;
if ~isfile(f), n = NaN; return; end
s = fileread(f);
n = numel(regexp(s, 'collision1 \{\s*id: \d+\s*name: "wamv', 'match')) + numel(regexp(s, 'collision2 \{\s*id: \d+\s*name: "wamv', 'match'));
end
function s = mark(b), if b, s = '○'; else, s = '×'; end, end
function s = num(x, f)
if nargin < 2, f = '%.1f'; end
if isempty(x) || isnan(x), s = '—'; else, s = sprintf(f, x); end
end
function s = ternary(c, a, b), if c, s = a; else, s = b; end, end
function v = getf(S, nm)
if isfield(S, nm), v = S.(nm); else, v = NaN; end
end
function s = dock_txt(R)
s = sprintf('%d', getf(R.dock, 'bay'));
if isfield(R.dock, 'lock_t') && ~isnan(R.dock.lock_t), s = sprintf('%s (%.1f s)', s, R.dock.lock_t); end
end
