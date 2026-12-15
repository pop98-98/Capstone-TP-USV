#!/usr/bin/env bash
# release.sh — 출발대에 묶인 배를 풀고 출발선 (동 0 · 북 -32 · 북향) 에 바로 놓는다
#
#   bash release.sh        # run_all.sh 로 가제보를 띄운 뒤, Simulink 에서 Run 을 누르기 직전에 한 번
#
#   풀자마자 출발선에 다시 놓음 — 묶여 있어도 출발대째 몇 m 밀려 있기 때문 (2026-12-12: 동 -2.9 m)
#   강의 goto.sh 와 같은 set_pose 서비스. 띄운 터미널과 같은 GZ_PARTITION 을 씀 (기본 hy1)
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
gz topic -t /vrx/release -m gz.msgs.Empty -p "" && echo "배를 풀었다 $(date +%T)"
gz service -s /world/haeyangnuri/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
   --req "name: \"wamv\", position: {x: 0.0, y: -32.0, z: 0.0}, orientation: {z: 0.70710678, w: 0.70710678}" > /dev/null \
  && echo "출발선에 놓았다 (북 -32 · 동 0 · 북향)"
