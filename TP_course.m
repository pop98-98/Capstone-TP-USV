function C = TP_course()
% TP_COURSE  haeyangnuri 월드의 장애물을 NED 로 — 판정과 그림에 쓴다
%   make_haeyang_world.py 의 숫자를 그대로 옮김 (ENU (동, 북) -> NED (북, 동))
%   C.circ  [북 동 반지름 종류]     종류 1 게이트 · 2 WP · 3 탐색 · 4 돔/펜더 · 5 기둥 · 6 진입/종료 게이트
%   C.rect  [북 동 반길이 반폭 축각]  축각 = 긴 축의 NED 방위 [rad]   (차단벽 · 도크 벽)
%   C.names 같은 차례의 이름

circ = [];  nm = {};
gates = [-26.0 4.5 0.0; -20.5 4.5 2.6; -15.0 4.5 2.6; -9.5 4.5 0.0; -4.0 4.5 -2.6; 1.5 4.5 -2.6];
for i = 1:6
    circ(end+1,:) = [gates(i,1), gates(i,3)+gates(i,2), 0.75, 1];  nm{end+1} = sprintf('gate%d_red', i);   %#ok<AGROW>
    circ(end+1,:) = [gates(i,1), gates(i,3)-gates(i,2), 0.75, 1];  nm{end+1} = sprintf('gate%d_green', i); %#ok<AGROW>
end
circ(end+1,:) = [10 0 0.5 2];      nm{end+1} = 'wp1_buoy';
circ(end+1,:) = [-14 -20 0.5 2];   nm{end+1} = 'wp2_buoy';
circ(end+1,:) = [28 -31 0.6 3];    nm{end+1} = 'search_red';
circ(end+1,:) = [23 -57 0.6 3];    nm{end+1} = 'search_green';
circ(end+1,:) = [7 -42 0.6 3];     nm{end+1} = 'search_yellow';
domes = [-34 -11; -44 -43; -54 -11; -64 -43; -31.8 -26; -31.8 -40; -49 -44.8; -59 -10.2; -67.5 -14];  % (동, 북)
for i = 1:size(domes,1)
    circ(end+1,:) = [domes(i,2) domes(i,1) 0.9 4];  nm{end+1} = sprintf('dome%d', i); %#ok<AGROW>
end
pil = [-39 -8.6; -59 -45.4; -67 -8.6];
for i = 1:3
    circ(end+1,:) = [pil(i,2) pil(i,1) 0.7 5];  nm{end+1} = sprintf('pillar%d', i); %#ok<AGROW>
end
gg = [-30 -10; -30 -20; -70 -34; -70 -44];  gn = {'obs_gate_in_red','obs_gate_in_green','goal_gate_red','goal_gate_green'};
for i = 1:4
    circ(end+1,:) = [gg(i,2) gg(i,1) 0.75 6];  nm{end+1} = gn{i}; %#ok<AGROW>
end
%  차단벽 — (동, 북, ENU yaw deg, 길이). 양 끝 펜더 반지름 0.9
bar = [-34.0 -33.5 91.2 22.0; -44.0 -20.5 88.6 22.0; -54.0 -33.5 91.6 22.0; -64.0 -20.5 88.8 22.0];
rect = [];  rn = {};
for i = 1:4
    th = bar(i,3)*pi/180;  aN = sin(th);  aE = cos(th);          % 긴 축 (NED)
    rect(end+1,:) = [bar(i,2) bar(i,1) bar(i,4)/2 0.45 atan2(aE, aN)];  rn{end+1} = sprintf('barrier%d', i); %#ok<AGROW>
    for s = [-1 1]
        circ(end+1,:) = [bar(i,2)+s*bar(i,4)/2*aN, bar(i,1)+s*bar(i,4)/2*aE, 0.9, 4];  %#ok<AGROW>
        nm{end+1} = sprintf('barrier%d_fender', i); %#ok<AGROW>
    end
end
%  도크 — 뒷벽 (북 29.8, 동 ±13.2) · 칸막이 넷 (동 ±4.3 · ±12.9, 북 22.5~29.5)
rect(end+1,:) = [29.8 0 13.2 0.3 pi/2];  rn{end+1} = 'dock_back';
for e = [-12.9 -4.3 4.3 12.9]
    rect(end+1,:) = [26.0 e 3.5 0.3 0];  rn{end+1} = 'dock_div'; %#ok<AGROW>
end
C.circ = circ;  C.cnames = nm;  C.rect = rect;  C.rnames = rn;
C.box  = [-46 -8; -70 -30];             % 가상경계선 — 북 범위 ; 동 범위
C.gap_in  = [-21 -9];   C.gap_out = [-45 -33];
C.gates = gates;
C.bays_e = [-8.6 0 8.6];  C.bay_n = [22.5 29.5];  C.bay_hw = 4.0;
C.hull = [4.9 2.46];
end
