function TP_export_img()
% TP_EXPORT_IMG  제출용 Simulink 화면 캡처 (요구조건 8-1 의 7 번 · 4-E3) -> img/
%
%   >> setup; TP_export_img
%
%   최상위 · 유도 · 미션 판단 · 제어 (아우터 · 이너 = 추력배분 포함) · 추진기 · Stateflow 차트 · 인지 이음새 · GCS
%   모델을 고친 뒤 (build_tp_models) 다시 부르면 그림이 모델과 맞춰짐

here = fileparts(mfilename('fullpath'));
f = fullfile(here, 'img');
if ~isfolder(f), mkdir(f); end
m = 'TP_1_vrx';
if ~bdIsLoaded(m), load_system(fullfile(here, [m '.slx'])); end

export_diagram(m, f);                                        % 최상위
subs = {'Guidance','Mission','RefModel','OuterLoop','InnerLoop','Thrusters', ...
        'BaySelect','SearchSelect','AvoidSeam','GateSeam','PlacardSeam','BuoySeam', ...
        'NavGpsImu','Gcs','LivePlots'};
for k = 1:numel(subs)
    export_diagram(m, f, subs{k});
end

%  Stateflow 차트 안 — 블록 그림으로 찍으면 겉 상자만 나옴. 차트 편집기 그림으로 따로
ch = find(sfroot, '-isa', 'Stateflow.Chart', 'Path', [m '/Mission/MissionFSM']);
sfprint(ch, 'png', fullfile(f, [m '__MissionFSM.png']));
fprintf('TP_export_img — %d 장 -> %s\n', numel(dir(fullfile(f, '*.png'))), f);
end
