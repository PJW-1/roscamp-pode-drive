#!/usr/bin/env bash
# 회전 안전 판(2026-12-10, 집 PC WSL): 장면 lap · cartw · cartn · tfix · tnav(scenes.RS_SCENES), 칸 main · new.
# 사용(WSL 안): run_cell.sh <장면> <칸> <N> [첫 번호]     예: run_cell.sh cartn new 5     판 이름 <장면>_<칸>_<번호>
#   RUNS_DIR 기본 ~/gz_runs/rs1210. 그 밖의 환경 변수(BUILD_DIR, DOMAIN 74, HEAVY_LOCK, GZ_LOCK, A, DRY_RUN)는 gzrun_lib.sh.
#   RS_PLACED  카트 놓인 시각 규칙(rs_judge.py가 읽음): first_ok(기본, 12-10까지) · first_model(12-11 3회차부터)
#   칸 main: 설치본 기본값 그대로(새 동작 끔). 아래 덮어쓰기 환경 변수를 주면 사용법 오류.
#   칸 new: 아래 덮어쓰기를 받는다(값은 영문 · 숫자 · _ . - 만).
#     FLEET_PARAM_OVERRIDES="키=값 ..."  관제 파라미터 사본에서 바꿀 키(원본에 없는 키면 멈춤, 공통 값
#                                        clean_max_laps · clean_edge_every는 바꿀 수 없음)
#     PODE_FSM_OVERRIDES="키=값 ..."     pode_fsm 파라미터. gz.launch.py에 이미 있는 follow_watch_s · follow_resend_max ·
#                                        loc_trust · loc_trust_recover는 fsm_<키>:=값으로, 그 밖은 빈칸으로 이어 launch 인자
#                                        한 개 fsm_set:="키=값 키=값"으로 넘긴다.
#                                        설치본 gz.launch.py가 fsm_set을 선언하지 않으면 멈춘다(main 코드에는 없음)
#     PODE_FSM_ROBOTS="pode1,pode2"      fsm_set을 받을 로봇(launch 인자 fsm_set_robots, 비우면 launch 기본값)
#     GZ_LAUNCH_EXTRA="이름:=값 ..."     launch 인자 덧붙임(예: cleaner_ahead_stop:=true cleaner_ahead_footprint:=true)
#   무거운 작업 잠금(HEAVY_LOCK) · gz.lock을 이 묶음 단위로 쥐고, 판마다 메모리 · precheck · GPU · RTF를 wrapper.log에 적는다.
#   칸 new는 판마다 rs_judge.py --early로 같은 항목이 두 판 깨졌는지 보고, 깨졌으면 STOP_<장면>_new를 쓰고 멈춘다.
#   끝에서 이 장면 · 칸의 끝난 판을 모두 rs_judge.py로 판정해 analysis_<장면>_<칸>.jsonl · judge_<장면>_<칸>.txt에 남긴다.
# 끝 코드: 0 모두 합격, 1 설정 · precheck 멈춤, 2 사용법, 3 판정 못 함(무효 세 번 · 판정 못 한 판 포함), 4 불합격 판이 있음.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
W=$(cd "$HERE/../../../.." && pwd)
KIND=rs
R=${RUNS_DIR:-$HOME/gz_runs/rs1210}
JUDGE=$HERE/rs_judge.py
WATCH=$HERE/cart_mover.py
WATCH_LEAD=5
FSM_LAUNCH_KEYS=" follow_watch_s follow_resend_max loc_trust loc_trust_recover "
. "$HERE/gzrun_lib.sh"

[ $# -ge 3 ] || { echo "usage: run_cell.sh <scene> <cell> <N> [first index]"; exit 2; }
SCENE=$1; CELL=$2; N=$3; FIRST=${4:-1}
case "$N$FIRST" in *[!0-9]*|"") echo "N and first index must be numbers"; exit 2 ;; esac
read -r SCEN ROBOTS < <(scenes_py "s = scenes.RS_SCENES['$SCENE']; scenes.rs_run('${SCENE}_${CELL}_1')
print(s.scenario, ','.join(s.robots))" 2>/dev/null) || { echo "bad scene or cell: $SCENE $CELL"; exit 2; }
SCEN=$HERE/$SCEN
[ -f "$SCEN" ] || { echo "no scenario $SCEN"; exit 2; }
mapfile -t LAUNCH_ARGS < <(scenes_py "print('\n'.join(scenes.rs_launch_args('$SCENE')))")
TOPICS="/central/events"
# 12-11: 회전 안전이 보낸 옮기기 경로(pode_fsm rotate_guard/path, 켤 때만 나옴)와 전역 · 지역 costmap도 넣는다
for r in ${ROBOTS//,/ }; do
  TOPICS="$TOPICS /$r/state /$r/sim/truth /$r/cmd_vel /$r/odom /$r/plan"
  TOPICS="$TOPICS /$r/rotate_guard/path /$r/local_costmap/costmap /$r/global_costmap/costmap"
done

# 칸 new 덮어쓰기
ok_kv() { case $1 in *=*) ;; *) return 1 ;; esac; case $1 in *[!A-Za-z0-9_.=-]*|=*|*=) return 1 ;; esac; }
EXTRA_LAUNCH=(); PARAM_EXTRA=""; PARAM_DIFF=""
if [ "$CELL" = off ]; then
  # off: new와 같은 관제 값 · launch 덧붙임을 받고 pode_fsm 새 동작만 뺀다
  [ -z "${PODE_FSM_OVERRIDES:-}${PODE_FSM_ROBOTS:-}" ] \
    || { echo "cell off takes no pode_fsm overrides (PODE_FSM_OVERRIDES, PODE_FSM_ROBOTS)"; exit 2; }
  case " ${GZ_LAUNCH_EXTRA:-} " in *" fsm_"*) echo "cell off takes no fsm_ launch args"; exit 2 ;; esac
fi
if [ "$CELL" = main ]; then
  [ -z "${FLEET_PARAM_OVERRIDES:-}${PODE_FSM_OVERRIDES:-}${PODE_FSM_ROBOTS:-}${GZ_LAUNCH_EXTRA:-}" ] \
    || { echo "cell $CELL takes no overrides (FLEET_PARAM_OVERRIDES, PODE_FSM_OVERRIDES, PODE_FSM_ROBOTS, GZ_LAUNCH_EXTRA)"; exit 2; }
else
  for kv in ${FLEET_PARAM_OVERRIDES:-}; do
    ok_kv "$kv" || { echo "bad FLEET_PARAM_OVERRIDES entry: $kv"; exit 2; }
    # 모든 칸 공통 값(scenes.BASE: 한 바퀴, 가장자리 끔)은 바꾸지 않는다(칸끼리 같은 조건으로 비교)
    case " clean_max_laps clean_edge_every " in *" ${kv%%=*} "*)
      echo "FLEET_PARAM_OVERRIDES cannot change the common key ${kv%%=*}"; exit 2 ;; esac
  done
  PARAM_EXTRA=${FLEET_PARAM_OVERRIDES:-}
  fsm_rest=""
  for kv in ${PODE_FSM_OVERRIDES:-}; do
    ok_kv "$kv" || { echo "bad PODE_FSM_OVERRIDES entry: $kv"; exit 2; }
    case $FSM_LAUNCH_KEYS in *" ${kv%%=*} "*) EXTRA_LAUNCH+=("fsm_${kv%%=*}:=${kv#*=}") ;;
      *) fsm_rest="${fsm_rest:+$fsm_rest }$kv" ;; esac
  done
  [ -n "$fsm_rest" ] && EXTRA_LAUNCH+=("fsm_set:=$fsm_rest")
  if [ -n "${PODE_FSM_ROBOTS:-}" ]; then
    case $PODE_FSM_ROBOTS in *[!A-Za-z0-9_,]*) echo "bad PODE_FSM_ROBOTS: $PODE_FSM_ROBOTS"; exit 2 ;; esac
    [ -n "$fsm_rest" ] || { echo "PODE_FSM_ROBOTS needs PODE_FSM_OVERRIDES keys for fsm_set"; exit 2; }
    EXTRA_LAUNCH+=("fsm_set_robots:=$PODE_FSM_ROBOTS")
  fi
  for a in ${GZ_LAUNCH_EXTRA:-}; do
    case $a in *:=*) ;; *) echo "bad GZ_LAUNCH_EXTRA entry: $a"; exit 2 ;; esac
    EXTRA_LAUNCH+=("$a")
  done
  PARAM_DIFF="fleet: ${PARAM_EXTRA:-none}; launch: ${EXTRA_LAUNCH[*]:-none}"
fi
prepare || exit 1
# pode_fsm 덮어쓰기를 받는 launch 인자가 설치본에 있는가(없으면 ros2 launch가 모르는 인자를 말없이 버린다)
if [ -n "${fsm_rest:-}" ]; then
  GZL=$BUILD_DIR/fleet_gz_sim/share/fleet_gz_sim/launch/gz.launch.py
  # 선언 꼴: ARGS 표의 줄 머리 키 "이름": (...) 또는 DeclareLaunchArgument("이름" (주석 · LaunchConfiguration은 아님)
  for arg in fsm_set ${PODE_FSM_ROBOTS:+fsm_set_robots}; do
    grep -qE "^[[:space:]]*[\"']$arg[\"'][[:space:]]*:|^[^#]*DeclareLaunchArgument\([[:space:]]*(name[[:space:]]*=[[:space:]]*)?[\"']$arg[\"']" "$GZL" 2>/dev/null \
      || { echo "launch arg $arg is not declared in $GZL: pode_fsm keys ($fsm_rest) cannot be passed"; exit 1; }
  done
fi
# DRY_RUN: 덧붙인 launch 인자를 한 줄에 하나씩(빈칸 든 fsm_set 값이 한 인자인지 보인다)
[ -n "${DRY_RUN:-}" ] && for a in "${EXTRA_LAUNCH[@]}"; do dry "launch arg: $a"; done
KEY=${SCENE}_$CELL
done_dirs() {
  local d
  for d in "$R/${KEY}_"*; do
    case $d in *.invalid_*|*.fail_*|*.aborted_*) continue ;; esac
    [ -e "$d/DONE" ] && echo "$d"
  done
}
if [ -n "$DRY_RUN" ]; then
  dry "scene $SCENE cell $CELL robots $ROBOTS; overrides: ${PARAM_DIFF:-none}; cart placed rule: ${RS_PLACED:-first_ok}"
  dry_params "$CELL" || exit 1
  for i in $(seq "$FIRST" $((FIRST + N - 1))); do dry_name "${KEY}_$i" "$CELL" "$SCEN"; done
  [ "$CELL" = new ] && dry "after each run: python3 $JUDGE --early <done $KEY runs>  (rc 5 -> STOP_$KEY, stop)"
  dry "python3 $JUDGE <done $KEY runs> --json $R/analysis_$KEY.jsonl > $R/judge_$KEY.txt"
  exit 0
fi
early_cell() {
  local dirs out rc
  mapfile -t dirs < <(done_dirs)
  [ ${#dirs[@]} -ge 2 ] || return 0
  out=$(python3 "$JUDGE" --early "${dirs[@]}" 2>>"$R/judge.err"); rc=$?
  out=${out##*$'\n'}
  if [ $rc = 5 ]; then
    echo "early stop: $out" > "$R/STOP_$KEY"; log "[$KEY] same item failed in two runs: $out -> stop"; return 1
  fi
  [ $rc = 0 ] || log "[$KEY] early check rc=$rc (judge.err), going on"
  return 0
}
status=0
batch_lock || exit 1
log "== rs $KEY start $(date -Is) overrides: ${PARAM_DIFF:-none}; cart placed rule: ${RS_PLACED:-first_ok}"
for i in $(seq "$FIRST" $((FIRST + N - 1))); do
  run_name "${KEY}_$i" "$CELL" "$SCEN" "$KEY"; rc=$?
  [ $rc = 1 ] && exit 1
  [ $rc = 3 ] && status=3
  if [ "$CELL" = new ]; then early_cell || break; fi
done
batch_unlock
mapfile -t dirs < <(done_dirs)
[ ${#dirs[@]} -gt 0 ] || { log "[$KEY] nothing to judge"; exit 3; }
python3 "$JUDGE" "${dirs[@]}" --json "$R/analysis_$KEY.jsonl" > "$R/judge_$KEY.txt" 2>> "$R/judge.err"; jrc=$?
cat "$R/judge_$KEY.txt" >> "$R/wrapper.log"
log "[$KEY] judged ${#dirs[@]} runs rc=$jrc -> $R/judge_$KEY.txt"
log "== rs $KEY end $(date -Is)"
[ $jrc != 0 ] && exit $jrc
exit $status
