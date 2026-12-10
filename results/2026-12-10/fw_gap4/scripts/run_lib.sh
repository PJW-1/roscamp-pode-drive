# run_gap4.sh가 source하는 판 도우미(시험 test_run_lib.py)
# 감시 · 기준을 바꿀 수 있는 환경 변수. 하나라도 있으면 판을 시작하지 않는다
OVERRIDE_VARS="WATCH_INTERVAL MEM_MIN_MB MEMINFO ROS2 NVIDIA_SMI PARAM_AFTER_S GPU_AFTER_S STOP_WAIT_S"

# 좀비는 끝난 것으로 본다
proc_alive() { local st; st=$(ps -o stat= -p "$1" 2>/dev/null) || return 1; case $st in Z*) return 1 ;; esac; }
group_alive() { ps -o stat= -g "$1" 2>/dev/null | grep -q '^[^Z]'; }

stop_group() {  # $1 = pgid. INT → 30 s → TERM → 5 s → KILL
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 30); do group_alive "$1" || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}

refuse_overrides() {  # 감시 · 기준 환경 변수가 있으면 1
  local v bad=""
  for v in $OVERRIDE_VARS; do [ -z "${!v+x}" ] || bad="$bad $v"; done
  [ -z "$bad" ] || { echo "refusing to start: environment overrides the watcher or criteria:$bad"; return 1; }
}

criteria_committed() {  # $1 = 저장소, $2 = 기준 파일. git이 아는 파일이고 HEAD와 같아야 0
  git -C "$1" ls-files --error-unmatch "$2" > /dev/null 2>&1 || { echo "criteria file not tracked: $2"; return 1; }
  git -C "$1" diff --quiet HEAD -- "$2" || { echo "criteria file differs from HEAD: $2"; return 1; }
}

read_criteria() {  # $1 = criteria_gap4.json → C_MEM_MIN_MB, C_WATCH_INTERVAL_S, C_RUN_TIMEOUT_MIN, C_RTF_RETRIES, C_GAP_O, C_GAP_N
  local vals
  vals=$(python3 - "$1" <<'PY'
import json, sys
c = json.load(open(sys.argv[1], encoding="utf-8"))
keys = ("mem_min_mb", "watch_interval_s", "run_timeout_min", "rtf_retries")
v = [c[k] for k in keys]
if not all(isinstance(x, int) and not isinstance(x, bool) and x >= 0 for x in v) or min(v[:3]) <= 0:
    sys.exit(f"bad criteria values {dict(zip(keys, v))}")
gaps = [c["cells"][k]["gap_m"] for k in ("O", "N")]
if gaps != [0.03, 0.04]:
    sys.exit(f"cell gaps must be the planned 0.03 / 0.04, got {gaps}")
print(*v, *gaps)
PY
) || return 1
  read -r C_MEM_MIN_MB C_WATCH_INTERVAL_S C_RUN_TIMEOUT_MIN C_RTF_RETRIES C_GAP_O C_GAP_N <<< "$vals"
}

guard_run() {  # $1 = 감시 스크립트, $2 = 판 pgid, $3 = 판 폴더, $4 = 시작 시각, $5 = 판 이름, $6 = 간격 s, $7 = 메모리 하한 MB
  # 감시가 0이 아닌 코드로 끝나거나(신호 포함), 판이 살아 있는데 감시가 끝나면 판을 멈추고 1
  bash "$1" "$2" "$3" "$4" "$5" "$6" "$7"
  local wrc=$? why=""
  [ $wrc = 0 ] || why="watcher exit $wrc"
  proc_alive "$2" && why="${why:+$why, }run still alive"
  [ -n "$why" ] || return 0
  echo "[$5] WATCHSTOP ($why): stopping the run, no run goes on without the watcher" | tee -a "$3/run_meta.txt"
  touch "$3/WATCHSTOP"
  stop_group "$2"
  return 1
}
