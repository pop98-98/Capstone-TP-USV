#!/usr/bin/env bash
# stop.sh — run_all.sh 가 띄운 것을 끈다. gz sim 까지 확실히 (요구조건 8-1 의 5 번)
#
#   bash stop.sh
#
#   run_all.sh 는 띄운 모든 프로세스에 TP_RUN=<번호> 를 달고 그 번호를 results/logs/run_id 에 적음.
#   이 스크립트는 **그 번호가 붙은 것만** 끈다 — 같은 PC 의 다른 가제보는 건드리지 않음
#   (강의 자료의 stop_vrx.sh 는 프로세스 이름으로 끄므로 남의 가제보까지 끔)
#   끝에 /vrx/contacts 기록을 세어 접촉 건수를 보임

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOGD="$HERE/results/logs"
RUNID="$(cat "$LOGD/run_id" 2>/dev/null)"
if [ -z "$RUNID" ]; then echo "띄운 기록이 없음 (results/logs/run_id) — 끌 것이 없다"; exit 0; fi

mine() {
  for d in /proc/[0-9]*; do
    p=${d#/proc/}; [ "$p" = "$$" ] && continue
    { tr '\0' '\n' < "$d/environ"; } 2>/dev/null | grep -qx "TP_RUN=$RUNID" && echo "$p"
  done
}
ps=$(mine)
if [ -n "$ps" ]; then
  echo "끈다 — 실행 번호 $RUNID · 프로세스 $(echo $ps | wc -w) 개"
  kill -TERM $ps 2>/dev/null
  for i in $(seq 1 10); do sleep 1; ps=$(mine); [ -z "$ps" ] && break; done
  [ -n "$ps" ] && { kill -KILL $ps 2>/dev/null; sleep 1; }
  ps=$(mine); [ -n "$ps" ] && echo "  [경고] 끝까지 남은 프로세스: $ps"
fi
left=$(for p in $(pgrep -f "[g]z sim"); do tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qx "TP_RUN=$RUNID" && echo $p; done)
[ -z "$left" ] && echo "gz sim — 이 실행의 것은 남지 않음" || echo "  [경고] gz sim 이 남음: $left"
rm -f "$LOGD/run_id"

C="$HERE/results/contacts.txt"
[ -f "$C" ] && python3 - "$C" <<'PY'
import re, sys, collections
s = open(sys.argv[1], errors='ignore').read()
pairs = re.findall(r'collision1 \{\s*id: \d+\s*name: "([^"]+)"\s*\}\s*collision2 \{\s*id: \d+\s*name: "([^"]+)"', s)
c = collections.Counter(b.split('::')[0] if a.startswith('wamv') else a.split('::')[0] for a, b in pairs)
print('가제보 접촉 — ' + ('없음' if not c else ', '.join(f'{k} {n}' for k, n in c.most_common())))
PY
exit 0
