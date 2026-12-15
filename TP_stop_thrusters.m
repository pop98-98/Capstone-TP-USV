function TP_stop_thrusters()
% TP_STOP_THRUSTERS  세 추진기에 0 N 을 몇 번 보낸다 — 추진기 플러그인은 마지막 값을 유지하므로
%   TP_1_vrx 의 StopFcn · TP_vrx_run 끝에서 부른다
try
    nd = ros2node(sprintf('/tp_stop_%d', randi(9999)));
    nm = {'left','right','bow'};  p = cell(1,3);
    for k = 1:3, p{k} = ros2publisher(nd, ['/wamv/thrusters/' nm{k} '/thrust'], 'std_msgs/Float64'); end
    msg = ros2message(p{1});  msg.data = 0;
    for i = 1:5, for k = 1:3, send(p{k}, msg); end, pause(0.1); end
    fprintf('추력 0 송신 (좌·우·선수)\n');
catch e
    warning('TP:stop', '추력 0 송신 실패: %s', e.message);
end
end
