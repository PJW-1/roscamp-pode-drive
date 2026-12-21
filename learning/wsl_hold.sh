#!/bin/bash
# WSL에서 돈다(gpu_run.sh가 부른다). Gazebo 판과 같은 무거운 작업 잠금 둘(flock)을 쥐고, 깃발 파일이 살아 있는 동안 기다린다.
# 쥐면 <깃발>.held를 쓴다. 깃발이 지워지거나, 깃발의 mtime이 STALE s 동안 바뀌지 않으면(gpu_run.sh가 강제로 죽어
# 심장 박동이 멈춤) 잠금을 놓고 끝난다. 뒤의 경우에는 남은 깃발도 지운다. mtime이 바뀐 때는 WSL의 단조 시계
# (/proc/uptime)로만 재므로 Windows와 WSL 시계가 어긋나거나 WSL 시계가 뒤로 가도 된다.
# 사용: bash wsl_hold.sh <깃발 파일(WSL 경로)> <STALE s> <잠금 파일 1> <잠금 파일 2>
FLAG=$1 STALE=$2 L1=$3 L2=$4
exec 7>>"$L1" 6>>"$L2"
mono() { cut -d. -f1 /proc/uptime; }
last_m="" seen=$(mono)
# 끝날 때: 표지를 지우고, 깃발이 아직 있으면(심장 박동이 멈춰 끝남) 그 깃발도 지운다
trap 'rm -f "$FLAG.held"; [ -e "$FLAG" ] && rm -f "$FLAG"' EXIT
alive() {
  [ -e "$FLAG" ] || return 1
  local m now
  m=$(stat -c %Y "$FLAG" 2>/dev/null) || return 1
  now=$(mono)
  if [ "$m" != "$last_m" ]; then last_m=$m seen=$now; fi
  [ $((now - seen)) -lt "$STALE" ]
}
# 기다리는 동안에도 2 s마다 깃발을 본다: 부른 쪽이 그만두면 남의 잠금이 풀리기를 끝까지 기다리지 않는다
until flock -w 2 7; do alive || exit 1; done
until flock -w 2 6; do alive || exit 1; done
alive || exit 1
date -Iseconds > "$FLAG.held"
while alive; do sleep 2; done
