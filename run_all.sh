#!/usr/bin/env bash
# run_all.sh — 월드 · 배 · 인지 노드를 한 번에 띄운다 (요구조건 8-1 의 4 번)
#
#   bash run_all.sh            # 띄우고 돌아옴 -> MATLAB 에서 setup -> TP_1_vrx 를 열고 Run
#   bash run_all.sh --matlab   # 띄운 뒤 MATLAB 까지 이 스크립트가 돌리고 (TP_vrx_run) 끝나면 stop.sh
#   bash run_all.sh offline    # 가제보 없이 오프라인 쌍둥이만 (MATLAB)
#   bash stop.sh               # 끝낼 때 — 이 스크립트가 띄운 것 (gz sim 포함) 을 끔
#
#   환경변수 (README 에도 적음)
#     ROS_DOMAIN_ID   기본 7    — MATLAB 의 ROS 네트워크 프로필 Domain ID 와 같아야 함
#     GZ_PARTITION    기본 hy1  — 같은 PC 에서 가제보를 둘 띄우면 서로 다른 값을 줄 것
#     TP_COURSE_DIR   기본 ~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트  (제공 월드 · 배 생성기)
#     SKIP_GUI_CHECK  1 이면 창 표시기 점검을 건너뜀 (점검이 재시작 횟수를 누적으로 세어 잘못 걸릴 때)
#     HEADLESS        1 이면 가제보 창 없이 서버만 (자리를 비우고 돌릴 때 — 화면이 잠에서 깨면 WSLg 가
#                     가제보 창을 닫고, 창이 닫히면 런치가 가제보 전체를 끔. 2026-12-12 두 번 겪음)
#     TP_CAM_SAVE     1 이면 게이트 인지 그림을 results/cam 에 2 초마다 남김 (보고서 · 확인용)
#     MATLAB_EXE      --matlab · offline 에서만 씀. 기본 Windows 의 R2026a
#     TRIAL           번호를 주면 (--matlab) 끝난 뒤 판정 · 보고서 · 접촉 기록을 results/trials/t<번호>/ 에 따로 둠
#                     다섯 번 모은 뒤 MATLAB 에서  TP_trials  → results/TP_trials.md (반복 시행 집계표)
#
#   띄우는 것
#     1. 가제보 — 제공 월드 haeyangnuri, 배를 출발선 (북 -32, 동 0, 북향) 에. 배는 묶어 둠 — Run 직전에 bash release.sh
#     2. 인지 노드 — perception/obstacle_avoider.py (점군 -> 회피 지령)
#                    perception/gate_detector.py   (카메라 -> 게이트 중심 방위)
#                    perception/placard_detector.py (카메라 -> 지정 표식 방위)
#                    perception/search_detector.py  (카메라 -> 부표 색 · 선회 방향). 넷 다 제어는 하지 않음
#     3. 접촉 기록 — /vrx/contacts -> results/contacts.txt
#   모든 프로세스에 TP_RUN=<번호> 를 달아 둠 — stop.sh 는 그 표가 붙은 것만 끔 (남의 가제보는 안 건드림)

set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RES="$HERE/results"; LOGD="$RES/logs"; mkdir -p "$LOGD"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}" GZ_PARTITION="${GZ_PARTITION:-hy1}" PYTHONNOUSERSITE=1
COURSE="${TP_COURSE_DIR:-$HOME/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트}"
MATLAB_EXE="${MATLAB_EXE:-/mnt/c/Program Files/MATLAB/R2026a/bin/matlab.exe}"
MODE="${1:-}"

matlab_run() {   # $1 = MATLAB 식
  [ -x "$MATLAB_EXE" ] || { echo "MATLAB 이 없다: $MATLAB_EXE  (MATLAB_EXE 로 지정)"; return 1; }
  local win; win="$(wslpath -w "$HERE")"
  "$MATLAB_EXE" -batch "cd('$win'); $1" < /dev/null 2>&1 | iconv -f cp949 -t utf-8 -c | grep -v "^\s*$"
}

if [ "$MODE" = offline ]; then
  matlab_run "TP_offline_run" | tee "$LOGD/offline.log"; exit 0
fi

#  ── 시작 전 점검 ──────────────────────────────────────────────────────────────
[ -f "$COURSE/TP_haeyang/run_haeyang.sh" ] || {
  echo "제공 월드를 못 찾음: $COURSE/TP_haeyang/run_haeyang.sh"
  echo "  강의 저장소를 받은 자리를 TP_COURSE_DIR 로 줄 것 — 예) TP_COURSE_DIR=~/Capstone-Design/1_2026-2학기_강의자료/60-텀프로젝트"
  exit 1; }
[ -f "$LOGD/run_id" ] && { echo "이미 떠 있는 것 같음 (results/logs/run_id). 먼저 bash stop.sh"; exit 1; }
if [ -z "${SKIP_GUI_CHECK:-}${HEADLESS:-}" ] && [ -f "$COURSE/../10-주차별-강의자료/W03_vrx_lite/check_gui.sh" ]; then
  if ! bash "$COURSE/../10-주차별-강의자료/W03_vrx_lite/check_gui.sh"; then
    echo; echo "가제보 창을 띄울 수 없는 상태라 시작하지 않는다."
    echo "  Windows PowerShell 에서  wsl --shutdown  뒤 새 터미널에서 다시"
    echo "  (창이 실제로 뜨는데 점검만 걸리면:  SKIP_GUI_CHECK=1 bash run_all.sh)"
    exit 1
  fi
fi
[ -n "${SKIP_GUI_CHECK:-}" ] && export WSLG_LOG=/dev/null   # run_haeyang.sh 안의 같은 점검도 건너뜀

set +u; source /opt/ros/humble/setup.bash; set -u          # ROS 설정 파일은 빈 변수를 참조함
RUNID="tp$$"; echo "$RUNID" > "$LOGD/run_id"
echo "텀프로젝트 — 실행 번호 $RUNID · ROS_DOMAIN_ID=$ROS_DOMAIN_ID · GZ_PARTITION=$GZ_PARTITION"
T0=$(date +%s)

GZMODE=gui
#  ── 1. 가제보 ─────────────────────────────────────────────────────────────────
if [ -z "${HEADLESS:-}" ]; then
  ( cd "$COURSE/TP_haeyang" && exec setsid env TP_RUN=$RUNID START_X=0 START_Y=-32 START_YAW=1.5708 \
      bash run_haeyang.sh lite "$GZMODE" ) > "$LOGD/gz.log" 2>&1 &
else
  #  창 없이 — 제공 스크립트의 headless 는 서버 렌더러가 ogre2 라 WSL 에서 카메라가 안 나오고
  #  15 분쯤 뒤 d3d12 안에서 죽음 (2026-12-12). 같은 명령을 받아 서버 렌더러만 ogre 로 바꿔 띄움
  LCMD=$(cd "$COURSE/TP_haeyang" && DRY=1 START_X=0 START_Y=-32 START_YAW=1.5708 \
         bash run_haeyang.sh lite headless 2>/dev/null | grep -m1 "^  ros2 launch")
  [ -n "$LCMD" ] || { echo "오류: 제공 스크립트에서 실행 명령을 못 읽음"; exit 2; }
  ( cd "$COURSE/TP_haeyang" && set +u && source ~/vrx_ws/install/setup.bash && eval "exec setsid env TP_RUN=$RUNID $LCMD \"extra_gz_args:=--render-engine-server ogre\"" ) \
      > "$LOGD/gz.log" 2>&1 &
fi
#  /vrx/release 는 구독만 있어 gz topic -l 에 안 뜸 (2026-12-11) — 분리 관절 상태 토픽으로 뜬 것을 봄
ok=0
for i in $(seq 1 90); do gz topic -l 2>/dev/null | grep -q /model/platform/detachable_joint/state && { ok=1; break; }; sleep 2; done
if [ $ok = 0 ]; then echo "오류: 가제보가 3 분 안에 뜨지 않음 — $LOGD/gz.log"; bash "$HERE/stop.sh"; exit 2; fi
sleep 8
#  배는 풀지 않음 — 출발대에 묶어 둔 채로 둠. Run 직전에 손으로  bash release.sh  (한 줄)
#  (전에는 MATLAB 의 첫 추력 지령에 자동으로 풀었으나, 출발 순간 MATLAB 이 몇 초 멈추면
#   풀린 배가 첫 지령 그대로 돌아 1 번 게이트 빨강 부표에 걸림 — 2026-12-15 세 번)
echo "1. 가제보 · RTF $(timeout 5 gz topic -e -t /stats -n 1 | grep real_time_factor | awk '{print $2}') · 배는 출발대에 묶어 둠 (bash release.sh 로 풂)"

#  ── 2. 인지 노드 ──────────────────────────────────────────────────────────────
for i in $(seq 1 30); do ros2 topic list 2>/dev/null | grep -q lidar_wamv_sensor/points && break; sleep 2; done
setsid env TP_RUN=$RUNID python3 "$HERE/perception/obstacle_avoider.py" > "$LOGD/avoider.log" 2>&1 &
sleep 3
grep -q "회피기 시작" "$LOGD/avoider.log" && echo "2. 인지 노드 — obstacle_avoider (/vfh/command · /vfh/oa_flag)" \
  || { echo "오류: 인지 노드가 안 떴음 — $LOGD/avoider.log"; tail -5 "$LOGD/avoider.log"; }
CAMD="${TP_CAM_SAVE:+$RES/cam}"     # TP_CAM_SAVE=1 이면 2 초마다 표시한 카메라 그림을 results/cam 에 남김
setsid env TP_RUN=$RUNID python3 "$HERE/perception/gate_detector.py" ${CAMD:+--ros-args -p save_dir:=$CAMD} > "$LOGD/gate.log" 2>&1 &
sleep 3
grep -q "게이트 인지 시작" "$LOGD/gate.log" && echo "   인지 노드 — gate_detector (/tp/gate — 적·녹 쌍 중심 방위)" \
  || { echo "오류: 게이트 인지 노드가 안 떴음 — $LOGD/gate.log"; tail -5 "$LOGD/gate.log"; }
#  지정 표식 — setup.m 의 dock_target 한 줄을 읽어 넘김 (값이 한 곳에만 있게)
DT=$(grep -m1 "^dock_target *=" "$HERE/setup.m" | sed "s/^[^']*'\([^']*\)'.*/\1/")
setsid env TP_RUN=$RUNID python3 "$HERE/perception/placard_detector.py" --ros-args -p target:=$DT ${CAMD:+-p save_dir:=$CAMD} \
    > "$LOGD/placard.log" 2>&1 &
sleep 3
grep -q "표식 인지 시작" "$LOGD/placard.log" && echo "   인지 노드 — placard_detector (/tp/placard — 지정 표식 $DT 의 방위)" \
  || { echo "오류: 표식 인지 노드가 안 떴음 — $LOGD/placard.log"; tail -5 "$LOGD/placard.log"; }
setsid env TP_RUN=$RUNID python3 "$HERE/perception/search_detector.py" > "$LOGD/search.log" 2>&1 &
sleep 3
grep -q "탐색 부표 인지 시작" "$LOGD/search.log" && echo "   인지 노드 — search_detector (/tp/buoy — 부표 색 · 규정 선회 방향)" \
  || { echo "오류: 탐색 인지 노드가 안 떴음 — $LOGD/search.log"; tail -5 "$LOGD/search.log"; }

#  ── 3. 접촉 기록 ──────────────────────────────────────────────────────────────
setsid env TP_RUN=$RUNID gz topic -e -t /vrx/contacts > "$RES/contacts.txt" 2>&1 &
echo "3. 접촉 기록 — results/contacts.txt   ($(( $(date +%s) - T0 )) s)"

if [ "$MODE" = --matlab ]; then
  echo "MATLAB — TP_vrx_run"
  rm -f "$LOGD/go"
  #  배는 MATLAB 이 sim 에 들어가기 직전 (TP_vrx_run 이 results/logs/go 를 남김) 에 풀고 출발선에 다시 놓음.
  #  손으로 할 때와 같은 순서 — bash release.sh 뒤 Run. 2026-12-16 VRX 5 회가 이 순서로 전부 완주 · 접촉 0
  ( for i in $(seq 1 1200); do [ -f "$LOGD/go" ] && break; sleep 0.5; done
    bash "$HERE/release.sh" ) > "$LOGD/release.log" 2>&1 &
  matlab_run "TP_vrx_run" | tee "$LOGD/vrx.log"
  bash "$HERE/stop.sh"
  if [ -n "${TRIAL:-}" ]; then
    TD="$RES/trials/t$TRIAL"; mkdir -p "$TD"
    cp "$RES/TP_vrx_report.md" "$RES/TP_vrx.mat" "$RES/TP_vrx_map.png" "$RES/TP_vrx_ts.png" "$RES/contacts.txt" "$LOGD/vrx.log" "$TD/" 2>/dev/null
    echo "시행 $TRIAL — results/trials/t$TRIAL 에 남김"
  fi
  exit 0
fi

cat <<EOF

다 떴다. 이제 MATLAB 에서
  >> cd('$(wslpath -w "$HERE" 2>/dev/null || echo "$HERE")')
  >> setup
  (WSL)  bash release.sh       % 배를 풀고 출발선에 놓음 — Run 누르기 바로 전에
  >> open_system('TP_1_vrx')      % Run 을 누름 — Finish 에 들면 스스로 멈추고 results/TP_vrx_report.md 를 씀
     (또는 >> TP_vrx_run   — RTF 를 재어 페이싱을 맞춘 뒤 같은 일을 함)
끝나면
  bash stop.sh
EOF
