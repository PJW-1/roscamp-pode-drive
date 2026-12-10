# run_gap4.sh가 source하는 판 도우미(시험 test_run_lib.py)
# shellcheck source=env_gap4.sh
source "$(dirname "${BASH_SOURCE[0]}")/env_gap4.sh"
# 감시 · 기준을 바꿀 수 있는 환경 변수. 하나라도 있으면 판을 시작하지 않는다
# BASH_ENV · ENV: bash가 감시 스크립트보다 먼저 읽는 파일이라, 감시 입력을 바꿀 수 있다
# RGIT_MNT: 기준 파일을 대조할 git 폴더를 바꿀 수 있다(env_gap4.sh)
OVERRIDE_VARS="WATCH_INTERVAL MEM_MIN_MB MEMINFO ROS2 NVIDIA_SMI PARAM_AFTER_S GPU_AFTER_S STOP_WAIT_S BASH_ENV ENV RGIT_MNT"

# 좀비는 끝난 것으로 본다
proc_alive() { local st; st=$(ps -o stat= -p "$1" 2>/dev/null) || return 1; case $st in Z*) return 1 ;; esac; }
group_alive() { ps -o stat= -g "$1" 2>/dev/null | grep -q '^[^Z]'; }

stop_group() {  # $1 = pgid, $2 = INT 뒤 기다림 s(기본 30). 무리가 없어지면 0, KILL 뒤에도 남으면 1, 잘못된 pgid면 2
  [ -n "$1" ] || return 0
  # 0 · 1 · 음수는 kill -- -N이 엉뚱한 무리(또는 모든 프로세스)를 가리킨다
  [[ $1 =~ ^[0-9]+$ ]] && [ "$1" -gt 1 ] || { echo "stop_group: refusing pgid '$1'"; return 2; }
  local w=${2:-30} i
  kill -INT -- "-$1" 2>/dev/null
  for ((i = 0; i < w; i++)); do group_alive "$1" || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null
  for ((i = 0; i < 5; i++)); do group_alive "$1" || return 0; sleep 1; done
  kill -KILL -- "-$1" 2>/dev/null
  for ((i = 0; i < 5; i++)); do group_alive "$1" || return 0; sleep 1; done
  echo "stop_group: group $1 still alive after KILL"
  return 1
}

refuse_overrides() {  # 감시 · 기준 환경 변수가 있으면 1
  local v bad=""
  for v in $OVERRIDE_VARS; do [ -z "${!v+x}" ] || bad="$bad $v"; done
  [ -z "$bad" ] || { echo "refusing to start: environment overrides the watcher or criteria:$bad"; return 1; }
}

criteria_committed() {  # $1 = 저장소, $2 = 기준 파일. git이 아는 파일이고 HEAD와 같아야 0
  rgit "$1" ls-files --error-unmatch "$2" > /dev/null 2>&1 || { echo "criteria file not tracked: $2"; return 1; }
  rgit "$1" diff --quiet HEAD -- "$2" || { echo "criteria file differs from HEAD: $2"; return 1; }
}

snapshot_criteria() {  # $1 = 저장소, $2 = 기준 파일, $3 = 사본 → 사본 = HEAD의 내용, CRIT_SHA = 그 sha256
  # 감시 · 판 스크립트는 작업 파일이 아니라 이 사본(커밋한 내용)을 읽는다
  criteria_committed "$1" "$2" || return 1
  local rel
  rel=$(rgit "$1" ls-files --full-name --error-unmatch "$2" 2>/dev/null) || return 1
  rgit "$1" show "HEAD:$rel" > "$3" || return 1
  cmp -s "$3" "$2" || { echo "criteria file changed during the check: $2"; return 1; }
  CRIT_SHA=$(sha256sum "$3" | cut -d' ' -f1)
}

criteria_unchanged() {  # $1 = 저장소, $2 = 기준 파일, $3 = 시작 때 sha. 판 사이마다 본다
  criteria_committed "$1" "$2" || return 1
  [ "$(sha256sum "$2" | cut -d' ' -f1)" = "$3" ] || { echo "criteria file changed since the start: $2"; return 1; }
}

mark_stop() {  # $1 = 결과 폴더, $2 = 까닭. 다음 호출도 새 판을 시작하지 않게 남긴다
  echo "$(date -Is) $2" >> "$1/STOP_ALL"
}

refuse_if_stopped() {  # $1 = 결과 폴더
  [ ! -e "$1/STOP_ALL" ] || { echo "an earlier call stopped all runs: $(cat "$1/STOP_ALL")"; return 1; }
}

read_criteria() {  # $1 = criteria_gap4.json 또는 criteria_gap4_corner.json → C_MEM_MIN_MB, C_WATCH_INTERVAL_S,
  #   C_RUN_TIMEOUT_MIN, C_RTF_RETRIES, C_GAP_O, C_GAP_N(판정 칸의 틈), C_CELL_N(판정 칸 N · N2),
  #   C_CORNER_O, C_CORNER_N(모서리 원호 반지름), C_ORDER(판 순서, 띄어 씀)
  local vals
  vals=$(python3 - "$1" <<'PY'
import json, sys
c = json.load(open(sys.argv[1], encoding="utf-8"))
keys = ("mem_min_mb", "watch_interval_s", "run_timeout_min", "rtf_retries")
v = [c[k] for k in keys]
if not all(isinstance(x, int) and not isinstance(x, bool) and x >= 0 for x in v) or min(v[:3]) <= 0:
    sys.exit(f"bad criteria values {dict(zip(keys, v))}")
# 판정 칸: 12-10 판 N(모서리 0), 8.4절 판 N2(모서리 0.12). O는 둘 다 모서리 0(키 없으면 0)
cells = c["cells"]
judged = [k for k in cells if k != "O"]
if "O" not in cells or judged not in (["N"], ["N2"]):
    sys.exit(f"cells must be O and N (5) or O and N2 (8.4), got {list(cells)}")
n = judged[0]
gaps = [cells[k]["gap_m"] for k in ("O", n)]
if gaps != [0.03, 0.04]:
    sys.exit(f"cell gaps must be the planned 0.03 / 0.04, got {gaps}")
corners = [float(cells[k].get("corner_m", 0.0)) for k in ("O", n)]
if corners != [0.0, 0.12 if n == "N2" else 0.0]:
    sys.exit(f"cell corner radii must be the planned O 0 / {n} {0.12 if n == 'N2' else 0}, got {corners}")
order = c.get("order", ["O", "N", "N", "O", "O", "N", "N", "O", "O", "N"])
if order != [x if x == "O" else n for x in "O N N O O N N O O N".split()]:
    sys.exit(f"run order must be O {n} {n} O O {n} {n} O O {n} (5.2), got {order}")
print(*v, *gaps, n, *corners, *order)
PY
) || return 1
  local order
  read -r C_MEM_MIN_MB C_WATCH_INTERVAL_S C_RUN_TIMEOUT_MIN C_RTF_RETRIES C_GAP_O C_GAP_N C_CELL_N C_CORNER_O \
    C_CORNER_N order <<< "$vals"
  C_ORDER=$order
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
