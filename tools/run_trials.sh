#!/usr/bin/env bash
# run_trials.sh — 떠 있는 가제보로 VRX 시행을 N 번 이어 돌리고 시행마다 결과를 results/trials/t<번호>/ 에 남긴다
#
#   bash run_all.sh            # 가제보 · 인지 노드 (한 번)
#   bash release.sh            # 배 풀기 (한 번)
#   bash tools/run_trials.sh 5 # 시행마다 배를 출발선 (북 -32 · 동 0 · 북향) 에 놓고 TP_vrx_run → 판정 · 보고서 보관
#   그 뒤 MATLAB:  TP_trials   → results/TP_trials.md (반복 시행 집계표)
#
#   시행 사이에 가제보를 다시 띄우지 않음 — 출발선에 놓는 것은 시행 **시작 전**의 자리 맞춤이고,
#   시행 중에는 배를 건드리지 않음 (요구조건 1 장: 출발선에서 한 번에 끝까지)
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RES="$HERE/results"; LOGD="$RES/logs"
N="${1:-5}"; FIRST="${2:-1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}" GZ_PARTITION="${GZ_PARTITION:-hy1}"
MATLAB_EXE="${MATLAB_EXE:-/mnt/c/Program Files/MATLAB/R2026a/bin/matlab.exe}"
RUNID="$(cat "$LOGD/run_id" 2>/dev/null)"
[ -n "$RUNID" ] || { echo "가제보가 떠 있지 않음 — bash run_all.sh 먼저"; exit 1; }
WIN="$(wslpath -w "$HERE")"
for k in $(seq "$FIRST" $((FIRST + N - 1))); do
  TD="$RES/trials/t$k"; rm -rf "$TD"; mkdir -p "$TD"
  echo "== 시행 $k  $(date +%T)"
  gz service -s /world/haeyangnuri/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
     --req 'name: "wamv", position: {x: 0.0, y: -32.0, z: 0.0}, orientation: {z: 0.70710678, w: 0.70710678}' > /dev/null
  #  접촉 기록 — 시행마다 새로 받음
  setsid env TP_RUN=$RUNID TP_TRIAL=$k gz topic -e -t /vrx/contacts > "$TD/contacts.txt" 2>&1 &
  CPID=$!
  "$MATLAB_EXE" -batch "cd('$WIN'); TP_vrx_run" < /dev/null 2>&1 | iconv -f cp949 -t utf-8 -c | grep --line-buffered -v '^\s*$' > "$TD/vrx.log"
  kill $CPID 2>/dev/null
  for p in $(pgrep -f "gz topic -e -t /vrx/contacts"); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "TP_TRIAL=$k" && kill $p; done
  cp "$RES/TP_vrx_report.md" "$RES/TP_vrx.mat" "$RES/TP_vrx_map.png" "$RES/TP_vrx_ts.png" "$TD/" 2>/dev/null
  grep -E "완주|주행 점수" "$TD/vrx.log" | sed 's/^/   /'
  echo "   가제보 접촉 보고 $(grep -c 'name: "wamv' "$TD/contacts.txt") 줄"
done
echo "== 끝 $(date +%T) — MATLAB 에서 TP_trials 로 집계표"
