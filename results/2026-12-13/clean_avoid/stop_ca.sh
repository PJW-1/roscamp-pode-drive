#!/usr/bin/env bash
# run_ca.sh · run_h4_ca.sh 판 하나를 밖에서 멈춘다(WSL): bash stop_ca.sh <판 폴더>
# 판 폴더 pids.txt(runner PID · 시작 시각, domain, partition, launch · bag · mover 묶음 번호)를 읽어 이 차례로 끈다:
#   1 실행기: 저장한 PID가 아직 이 판의 실행기인지(명령 줄에 run_ca.sh · run_h4_ca.sh, 시작 시각이 같음) 보고 TERM을 보낸다.
#     실행기는 TERM에 자식(감시 도구 · launch · bag)을 끄고 잠금을 놓고 끝난다. 90 s까지 기다린다.
#     실행기는 판을 다시 띄우지 않는다(한 번 부를 때 한 판, 다시 돌기 고리 없음).
#   2 실행기가 90 s 뒤에도 살아 있으면: launch 묶음(launch에 INT → 60 s → TERM → 5 s → KILL), bag · mover 묶음
#     (INT → 30 s → TERM → 5 s → KILL)을 먼저 끄고, 그다음에야 실행기를 KILL한다(Gazebo가 살아 있는 채 잠금이 풀리지 않게).
#     묶음 안의 프로세스는 환경 GZ_PARTITION이 이 판 값인 것만 신호한다(PID가 남에게 다시 쓰였으면 건너뛰고 적는다).
#   2b AMCL 리더(ca_amcl_params.py, 실행기가 setsid로 띄움, 잠금 fd 없음): 이 판 GZ_PARTITION이고 명령 줄이 맞으면 TERM.
#   3 남은 ros2 bag record · ros2 launch · gz sim 가운데 환경 ROS_DOMAIN_ID가 이 판 도메인인 것: PID와 명령 줄을 찍고 INT → 10 s → KILL.
# 다른 도메인 프로세스는 건드리지 않는다. 판정은 하지 않는다(판 폴더는 그대로 둔다).
[ -f "${1:-}/pids.txt" ] || { echo "usage: stop_ca.sh <run folder with pids.txt>"; exit 2; }
RUN_DIR=$1
P=$RUN_DIR/pids.txt
get() { awk -v k="$1" -v f="${2:-2}" '$1 == k {print $f}' "$P" | tail -n 1; }
start_time() { sed 's/.*) //' "/proc/$1/stat" 2>/dev/null | cut -d' ' -f20; }
cmd() { tr '\0' ' ' < "/proc/$1/cmdline" 2>/dev/null | cut -c1-200; }
log() { echo "$(date -Is) stop_ca: $*" >> "$RUN_DIR/run_meta.txt"; echo "$*"; }
runner=$(get runner); runner_t=$(get runner 3); launch=$(get launch); bag=$(get bag); mover=$(get mover); amcl=$(get amcl_params)
dom=$(get domain); part=$(get partition)
case $dom in [7-9][0-9]) ;; *) echo "bad domain '$dom' in $P"; exit 2 ;; esac
log "runner=$runner launch=$launch bag=$bag mover=$mover domain=$dom partition=$part"

runner_ok() {  # 저장한 PID가 아직 이 판의 실행기인가
  { [ -n "$runner" ] && kill -0 "$runner" 2>/dev/null; } || return 1
  case $(cmd "$runner") in *run_ca.sh*|*run_h4_ca.sh*) ;; *) return 1 ;; esac
  [ -n "$runner_t" ] && [ "$(start_time "$runner")" = "$runner_t" ]
}
group_pids() { [ -n "$1" ] && ps -eo pid=,pgid= 2>/dev/null | awk -v g="$1" '$2 == g {print $1}'; }
mine() { [ -n "$part" ] && tr '\0' '\n' < "/proc/$1/environ" 2>/dev/null | grep -qx "GZ_PARTITION=$part"; }
members() {  # 묶음 $1 안에서 GZ_PARTITION이 이 판 값인 PID들
  local p
  for p in $(group_pids "$1"); do mine "$p" && echo "$p"; done
}
stop_members() {  # $1 묶음, $2 처음 신호 뒤 기다릴 초, $3 launch면 launch 프로세스에만 먼저 INT
  local m p
  [ -n "$1" ] || return 0
  for p in $(group_pids "$1"); do mine "$p" || log "group $1: not of this run, skipped: $p $(cmd "$p")"; done
  m=$(members "$1")
  [ -n "$m" ] || return 0
  if [ "${3:-}" = launch ] && echo "$m" | grep -qx "$1"; then kill -INT "$1" 2>/dev/null
  else echo "$m" | xargs -r kill -INT 2>/dev/null; fi
  for _ in $(seq 1 "$2"); do [ -n "$(members "$1")" ] || return 0; sleep 1; done
  members "$1" | xargs -r kill -TERM 2>/dev/null; sleep 5
  members "$1" | xargs -r kill -KILL 2>/dev/null
}

if runner_ok; then
  kill -TERM "$runner"
  for _ in $(seq 1 90); do runner_ok || break; sleep 1; done
  if runner_ok; then
    log "runner $runner still alive 90 s after TERM: stopping its launch, bag and mover first"
    stop_members "$launch" 60 launch
    stop_members "$bag" 30
    stop_members "$mover" 30
    # 기다리는 동안 실행기가 끝나 PID가 남에게 다시 쓰였을 수 있다: 신원을 다시 보고 KILL한다
    if runner_ok; then log "KILL runner $runner"; kill -KILL "$runner"; fi
  fi
elif [ -n "$runner" ] && kill -0 "$runner" 2>/dev/null; then
  log "PID $runner is no longer this run's runner, not signalled: $(cmd "$runner")"
fi
stop_members "$launch" 60 launch
stop_members "$bag" 30
stop_members "$mover" 30
if [ -n "$amcl" ] && kill -0 "$amcl" 2>/dev/null; then
  case $(cmd "$amcl") in
    *ca_amcl_params.py*) if mine "$amcl"; then log "TERM amcl reader $amcl"; kill -TERM "$amcl"
                         else log "amcl reader $amcl is not of this run, not signalled"; fi ;;
    *) log "PID $amcl is no longer this run's amcl reader, not signalled: $(cmd "$amcl")" ;;
  esac
fi

in_domain() {
  local p
  for p in $(pgrep -f "ros2 bag record|ros2 launch|gz sim" 2>/dev/null); do
    tr '\0' '\n' < "/proc/$p/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$dom" && echo "$p"
  done
}
left=$(in_domain)
if [ -n "$left" ]; then
  for p in $left; do log "left in domain $dom, INT: $p $(cmd "$p")"; done
  # shellcheck disable=SC2086
  kill -INT $left 2>/dev/null; sleep 10
  for p in $(in_domain); do log "still left in domain $dom, KILL: $p $(cmd "$p")"; kill -KILL "$p" 2>/dev/null; done
fi
log "done, left in domain $dom: $(in_domain | tr '\n' ' ')"
