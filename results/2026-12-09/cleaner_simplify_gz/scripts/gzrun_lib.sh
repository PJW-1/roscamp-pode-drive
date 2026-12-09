# 상자 · 좁은 곳 판 실행 스크립트가 함께 쓰는 함수(run_box.sh · run_narrow.sh가 source한다).
# G9 run_boards.sh · run_g9_native.sh, G9b run_yield.sh · run_native.sh · guard.sh에서 옮겨 이 PC(학원, 네이티브 Linux)에 맞췄다.
# 부르는 쪽이 정하는 것: KIND(box|narrow), HERE, R(판 폴더 뿌리), JUDGE(판정 도구), WATCH(끝 · 상자 도구), TOPICS(bag)
# 환경 변수
#   BUILD_DIR   설치본(install) 폴더(기본 $A/ws_simplify/install). 빌드는 주 세션이 한다
#   PARAMS_SRC  관제 파라미터 원본(기본 BUILD_DIR 설치본 fleet_core의 data/fleet_params.yaml)
#   DOMAIN      ROS_DOMAIN_ID(기본 61)
#   DRY_RUN=1   실행할 명령과 파라미터 차이만 찍고 아무것도 띄우지 않는다
# ROS setup 스크립트가 빈 변수를 읽으므로 set -u를 쓰지 않는다
A=/home/ane/ros2camp/academy_1207_pm
BUILD_DIR=${BUILD_DIR:-$A/ws_simplify/install}
DOMAIN=${DOMAIN:-61}
LOCK=$A/gz.lock
RTF_RETRIES=2  # 실시간 비 < 0.9 판은 같은 이름으로 이만큼 다시 돈다
GZ_RE='^gz sim( |$)'  # 실제 gz sim 프로세스만(남의 셸 명령 줄 안의 글자는 안 잡음)
LOCK_POLL_S=${LOCK_POLL_S:-20}
lpid=""; bpid=""; wpid=""

log() { if [ -n "$DRY_RUN" ]; then echo "$*"; else echo "$*" | tee -a "$R/wrapper.log"; fi; }
dry() { echo "DRY: $*"; }
scenes_py() { python3 -c "import sys; sys.path.insert(0, '$HERE'); import scenes; $1"; }

# 설치본 fleet_core의 fleet_params.yaml 경로(하위 셸에서 찾아 지금 환경은 바꾸지 않는다)
resolve_params_src() {
  [ -n "${PARAMS_SRC:-}" ] && { echo "$PARAMS_SRC"; return 0; }
  bash -c 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; source "$1/local_setup.bash" >/dev/null 2>&1 || exit 1
python3 -c "import fleet_core, os; print(os.path.join(os.path.dirname(fleet_core.__file__), \"data\", \"fleet_params.yaml\"))"' \
    _ "$BUILD_DIR" 2>/dev/null
}

# 관제 파라미터 사본 $1: PARAMS_SRC에서 칸 $2의 줄 값만 바꾸고(뒤 주석은 그대로) 바뀌었는지 본다.
# 원본에 없는 키는 더하지 않고 멈춘다(관제가 모르는 키는 거절한다)
write_params() {
  local P=$1 cell=$2 key val set=0 want
  cp "$PARAMS_SRC" "$P" || return 1
  want=$(scenes_py "print('\n'.join(f'{k} {v}' for k, v in scenes.cell_params('$KIND', '$cell').items()))") \
    || { echo "params: bad cell $cell"; return 1; }
  while read -r key val; do
    [ -n "$key" ] || continue
    grep -qE "^$key:" "$P" || { echo "params: $key not in $PARAMS_SRC (build the branch that adds it)"; return 1; }
    sed -i -E "s/^$key: [^ #]+( +#|$)/$key: $val\1/" "$P"
    grep -qE "^$key: $val( |$)" "$P" || { echo "params: $key not set to $val"; return 1; }
    set=$((set + 1))
  done <<< "$want"
  [ "$set" -gt 0 ] || { echo "params: nothing set"; return 1; }
}

# 판을 띄울 셸 환경: ROS, 설치본, 도메인 · localhost · GZ_PARTITION(simenv.sh)
setup_env() {
  source /opt/ros/jazzy/setup.bash
  source "$HOME/pinky_deps_ws/install/local_setup.bash" 2>/dev/null
  source "$BUILD_DIR/local_setup.bash" || { echo "no build at $BUILD_DIR"; return 1; }
  source "$A/simenv.sh" "$DOMAIN" || return 1
  unset RMW_IMPLEMENTATION FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE FASTDDS_BUILTIN_TRANSPORTS
  export GZ_PARTITION GZ_IP
}

stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
on_signal() {
  for g in $wpid $bpid $lpid; do stop_group "$g"; done
  exit 130
}

# 장면 묶음 잠금: gz.lock이 비고, 메모리가 되고(MemAvailable ≥ 3000 MB), 다른 gz sim이 없을 때만 쥔다.
# 기다리는 동안은 쥐지 않는다. 남의 차례는 끝까지 기다린다(시간 제한 없음, 10분마다 기록)
mem_ok() { [ "$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)" -ge 3000 ]; }
take_when_free() {  # fd 9가 gz.lock에 열려 있을 때. $1 기록 머리, $2 기다릴 상한(초, 없으면 끝까지). 넘으면 1(쥐지 않음)
  local next=0 until=$((SECONDS + ${2:-0}))
  while :; do
    if mem_ok && flock -n 9; then
      pgrep -f "$GZ_RE" > /dev/null || return 0
      flock -u 9
    fi
    [ -n "${2:-}" ] && [ $SECONDS -ge $until ] && return 1
    if [ $SECONDS -ge $next ]; then
      log "$1 waiting for gz.lock, memory and no other gz sim, holding nothing $(date +%T)"
      next=$((SECONDS + 600))
    fi
    sleep "$LOCK_POLL_S"
  done
}
# fd 9가 gz.lock을 가리키고 이 셸이(부모가 넘긴 같은 fd로) 쥐고 있는가. 남이 쥐었으면 거짓
lock_ok() {
  [ "$(readlink "/proc/$BASHPID/fd/9" 2>/dev/null)" = "$(readlink -f "$LOCK")" ] && flock -n 9
}
# 부모가 쥐고 fd 9를 넘겼으면(GZ_LOCK_HELD = 부모 PID) 그 fd를 쓴다: 쥐고 있고 다른 gz sim이 없으면 그대로,
# 아니면 같은 fd로 놓고 기다려 다시 쥔다(새로 열면 부모가 쥔 잠금을 자기가 기다리게 된다). 놓기는 쥔 셸만 한다
batch_lock() {
  if [ -n "${GZ_LOCK_HELD:-}" ] && [ "$GZ_LOCK_HELD" = "$PPID" ] \
      && [ "$(readlink "/proc/$BASHPID/fd/9" 2>/dev/null)" = "$(readlink -f "$LOCK")" ]; then
    lock_regain "[$KIND]"; return 0
  fi
  unset GZ_LOCK_HELD
  exec 9>>"$LOCK" || return 1
  take_when_free "[$KIND]"
  export GZ_LOCK_HELD=$BASHPID
  log "[$KIND] gz.lock taken $(date +%T)"
}
batch_unlock() {
  [ "${GZ_LOCK_HELD:-}" = "$BASHPID" ] || return 0
  flock -u 9; exec 9>&-
  unset GZ_LOCK_HELD
  log "[$KIND] gz.lock released $(date +%T)"
}
# 묶음 안에서 기다릴 때(메모리, 남은 gz sim): 놓고 기다린 뒤 다시 쥔다.
# 부모가 넘긴 fd 9는 부모와 같은 열린 파일이라 부모 몫도 함께 놓였다가 다시 쥐어진다(부모는 자식을 기다리는 중)
# $2: 기다릴 상한(초). 넘으면 1(잠금을 쥐지 않은 채)
lock_pause() {
  flock -u 9
  log "$1 gz.lock released while waiting $(date +%T)"
  take_when_free "$1" "${2:-}" || { log "$1 still not free after ${2} s $(date +%T)"; return 1; }
  log "$1 gz.lock taken again $(date +%T)"
}
# 쥐고 있고 다른 gz sim이 없으면 그대로, 아니면 놓고 기다려 다시 쥔다(자식이 놓은 채 끝났을 때 부모가 부른다)
lock_regain() {
  lock_ok && ! pgrep -f "$GZ_RE" > /dev/null && return 0
  lock_pause "$1 regain:"
}

# 판 전: 메모리(available ≥ 3000 MB까지 잠금을 놓고 기다림), free -m, GPU 한 줄, 렌더링 변수, precheck. precheck rc ≠ 0이면 1
pre_run() {
  local n=$1 rc
  mem_ok || lock_pause "[$n] memory below 3000 MB:"
  {
    echo "[$n] pre $(date -Is)"
    free -m
    echo "gpu: $(nvidia-smi --query-gpu=name,driver_version --format=csv,noheader 2>&1 | head -1)"
    echo "render env: $(env | grep -E '^(LIBGL|GALLIUM|MESA|__GLX|__NV|DISPLAY|WAYLAND|QT_QPA|OGRE|GZ_)' | sort | tr '\n' ' ')"
  } >> "$R/wrapper.log" 2>&1
  "$A/precheck.sh" "$DOMAIN" 9>&- >> "$R/wrapper.log" 2>&1; rc=$?
  log "[$n] precheck rc=$rc"
  [ "$rc" = 0 ]
}

# 판 하나: 판 폴더, 파라미터 사본, launch · bag · 감시 도구, 메모리 기록. 묶음 잠금(batch_lock) 안에서 돈다. 설정이 틀리면 1
# start_cmds는 부르는 쪽이 정한다: LAUNCH_CMD(배열), WATCH_CMD(배열), WATCH_LEAD(초)
one() {
  local n=$1 cell=$2 scen=$3 out=$R/$1 t0 el avail rss
  mkdir -p "$out" || return 1
  local P=$out/fleet_params.yaml
  write_params "$P" "$cell" >> "$out/run_meta.txt" 2>&1 || { log "[$n] params copy failed"; return 1; }
  lock_ok || { log "[$n] gz.lock not held"; return 1; }
  # 다른 gz sim이 돌면(앞 판이 내려가는 중이거나 남의 판) 잠금을 놓고 2분까지 기다린다. 넘으면 설정 실패(옛 도구와 같음)
  if pgrep -f "$GZ_RE" > /dev/null; then
    lock_pause "[$n] another gz sim runs:" 120 || return 1
  fi
  t0=$(date +%s)
  echo "[$n] start $(date -Is) code=$CODE kind=$KIND cell=$cell scenario=$scen domain=$DOMAIN build=$BUILD_DIR" \
       "params_src=$PARAMS_SRC gz_partition=$GZ_PARTITION" >> "$out/run_meta.txt"
  echo "launch: ${LAUNCH_ARGS[*]}" >> "$out/run_meta.txt"
  grep -E "^clean_(max_laps|edge_every|box_skip|box_clear_m|keep_line|deadlock_s):" "$P" >> "$out/run_meta.txt"
  # 감시 도구를 먼저 띄운다(첫 CLEAN_LAP_START를 놓치지 않게, G9 학원 판과 같다). fd 9(잠금)는 넘기지 않는다
  setsid python3 "$WATCH" --run "$n" --out "$out" > "$out/$(basename "$WATCH" .py).log" 2>&1 9>&- &
  wpid=$!
  # bag도 launch 전에 띄운다(옛 판 bag은 첫 CLEAN_LAP_START를 놓친 일이 있다)
  # shellcheck disable=SC2086
  setsid ros2 bag record -o "$out/bag" -s mcap $TOPICS > "$out/bag.log" 2>&1 9>&- &
  bpid=$!
  sleep "$WATCH_LEAD"
  setsid timeout -s INT -k 60 20m ros2 launch fleet_gz_sim gz.launch.py "${LAUNCH_ARGS[@]}" scenario:="$scen" \
      fleet_params_file:="$P" result_dir:="$out" > "$out/launch.log" 2>&1 9>&- &
  lpid=$!
  # 메모리: 10 s마다 MemAvailable(MB), gz sim RSS 합(MB), load. 1500 MB 밑이면 판을 멈춘다(MEMSTOP)
  echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
  while kill -0 $lpid 2>/dev/null && kill -0 $wpid 2>/dev/null; do
    el=$(( $(date +%s) - t0 ))
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    rss=$(ps -eo rss,args | awk '$2 == "gz" && $3 == "sim" {s+=$1} END {print int(s/1024)}')
    echo "$el $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$n] MEMSTOP MemAvailable ${avail} MB" >> "$out/run_meta.txt"; touch "$out/MEMSTOP"; break
    fi
    sleep 10
  done
  echo "[$n] end after $(( $(date +%s) - t0 ))s $(date -Is)" >> "$out/run_meta.txt"
  stop_group $wpid; stop_group $bpid; stop_group $lpid
  wpid=""; bpid=""; lpid=""
  sleep 3
  ps -eo pid,pgid,args | grep -E "gz sim|ros2 launch|ros2 bag|controller_server|component_container|parameter_bridge" \
    | grep -v grep >> "$out/leftover_ps.txt"
  { echo "[$n] post $(date -Is)"; free -m; } >> "$R/wrapper.log" 2>&1
}

# 판정 도구 --check 출력(JSON 한 줄)과 끝 코드 -> "ok", "rtf <값>", "fail <까닭>"
classify() {
  python3 - "$1" "$2" "$3" <<'EOF'
import json, sys
rc, text, memstop = int(sys.argv[1]), sys.argv[2], sys.argv[3] == "1"
try:
    r = json.loads(text.strip().splitlines()[-1])
except Exception:
    print("fail analyze"); sys.exit()
why = list(r.get("discard") or r.get("invalid") or [])
end = r.get("end_why", "laps_end" if not why else None)
if memstop and not any("MEMSTOP" in w for w in why):
    why.append("MEMSTOP")
if "end_why" in r and end not in ("laps_end", "limit"):
    why.append(f"end {end}")
if rc not in (0, 3):
    print("fail analyze")
elif not why:
    print("ok")
# RTF < 0.9 판은 다른 까닭이 함께 있어도 무효(실패로 세지 않음)
elif any(w.startswith("real-time factor") for w in why):
    print(f"rtf {r.get('rtf')}")
else:
    def key(w):
        if w.startswith("real-time factor"):
            return "rtf"
        if w.startswith("box pose"):
            return "box_pose"
        if w.startswith(("run did not end", "end ")):
            return "end"
        if "MEMSTOP" in w:
            return "memstop"
        return w.split(" ")[0]
    print("fail " + "|".join(sorted({key(w) for w in why})))
EOF
}

# 판 이름 하나를 돈다. 무효(RTF < 0.9)면 같은 이름으로 RTF_RETRIES번까지 다시, 그 밖의 실패(설정 · 분석 오류 ·
# 비정상 끝 · MEMSTOP · 상자 자세)는 한 번 더 돌고, 같은 실패가 두 번이면 그 칸을 멈춘다(STOP_<칸 키>).
# 끝 표시(DONE)가 있는 판 폴더는 건너뛰고, 없는 폴더는 .aborted_<시각>으로 옮겨 다시 돈다. $1 판 이름 $2 칸 $3 시나리오 $4 칸 키
run_name() {
  local n=$1 cell=$2 scen=$3 key=$4 invalid=0 fail1="" try check rc res
  [ -e "$R/STOP_ALL" ] && { log "STOP_ALL: $(cat "$R/STOP_ALL")"; return 1; }
  [ -e "$R/STOP_$key" ] && { log "[$n] skipped: $key stopped ($(cat "$R/STOP_$key"))"; return 0; }
  [ -e "$R/$n/DONE" ] && { log "[$n] exists, skip"; return 0; }
  # 끝 표시가 없는 폴더는 끊긴 판: 옮기고 다시 돈다
  [ -e "$R/$n" ] && { mv "$R/$n" "$R/$n.aborted_$(date +%m%d_%H%M%S)"; log "[$n] unfinished folder moved aside"; }
  for try in 1 2 3 4 5; do
    check=""; rc=""
    pre_run "$n" || { echo "precheck rc != 0 before $n" > "$R/STOP_ALL"; log "[$n] precheck failed: stop"; return 1; }
    log "[$n] run start (try $try) $(date -Is)"
    if one "$n" "$cell" "$scen"; then
      check=$(python3 "$JUDGE" --check "$R/$n" 2>"$R/$n/check.err"); rc=$?
      res=$(classify "$rc" "$check" "$([ -e "$R/$n/MEMSTOP" ] && echo 1 || echo 0)")
    else
      res="fail setup"
    fi
    log "[$n] try $try: $res check rc=${rc:-} $check"
    case $res in
      ok) date -Is > "$R/$n/DONE"; return 0 ;;
      rtf*)
        invalid=$((invalid + 1))
        mv "$R/$n" "$R/$n.invalid_$invalid"
        log "[$n] invalid run (${res#rtf }), not counted as a failure"
        [ $invalid -gt $RTF_RETRIES ] && { log "[$n] invalid $invalid times: undetermined"; return 3; } ;;
      fail*)
        [ -e "$R/$n" ] && mv "$R/$n" "$R/$n.fail_$try"
        if [ -z "$fail1" ]; then fail1=$res; continue; fi
        if [ "$res" = "$fail1" ]; then
          echo "$n: $res twice" > "$R/STOP_$key"; log "[$n] same failure twice ($res): $key stopped"
        else
          log "[$n] two different failures ($fail1, $res): name left undetermined"
        fi
        return 3 ;;
    esac
  done
  return 3
}

# DRY_RUN: 판 이름 하나에 대해 할 일을 찍는다
dry_name() {
  local n=$1 cell=$2 scen=$3
  dry "[$n] wait until MemAvailable >= 3000 MB; log free -m, nvidia-smi --query-gpu=name,driver_version --format=csv,noheader, render env"
  dry "[$n] $A/precheck.sh $DOMAIN  (rc != 0 -> STOP_ALL)"
  dry "[$n] mkdir $R/$n; write_params $R/$n/fleet_params.yaml (cell $cell)"
  dry "[$n] inside the scene lock: $LOCK taken once per scene when free and no other gz sim runs (holding nothing while waiting), released when the scene ends"
  dry "[$n] setsid python3 $WATCH --run $n --out $R/$n &"
  dry "[$n] setsid ros2 bag record -o $R/$n/bag -s mcap $TOPICS &"
  dry "[$n] sleep $WATCH_LEAD"
  dry "[$n] setsid timeout -s INT -k 60 20m ros2 launch fleet_gz_sim gz.launch.py ${LAUNCH_ARGS[*]} scenario:=$scen fleet_params_file:=$R/$n/fleet_params.yaml result_dir:=$R/$n &"
  dry "[$n] python3 $JUDGE --check $R/$n  (rtf < 0.9 -> rerun up to $RTF_RETRIES times; same failure twice -> stop the cell)"
  python3 "$WATCH" --run "$n" --dry-run | sed "s/^/DRY: [$n] plan /"
}

# DRY_RUN: 칸 파라미터 사본과 원본의 차이
dry_params() {
  local cell=$1 tmp
  tmp=$(mktemp -d)
  dry "params source $PARAMS_SRC, cell $cell:"
  if write_params "$tmp/fleet_params.yaml" "$cell"; then
    diff -u "$PARAMS_SRC" "$tmp/fleet_params.yaml" | sed 's/^/DRY:   /'
    rm -rf "$tmp"; return 0
  fi
  rm -rf "$tmp"; return 1
}

# 실행 앞 공통 확인. 0 계속
prepare() {
  PARAMS_SRC=$(resolve_params_src)
  if [ -z "$PARAMS_SRC" ] || [ ! -f "$PARAMS_SRC" ]; then
    echo "no params file (PARAMS_SRC='$PARAMS_SRC', BUILD_DIR=$BUILD_DIR)"; return 1
  fi
  CODE=$(git -C "$W" rev-parse HEAD 2>/dev/null || echo unknown)
  if [ -n "$DRY_RUN" ]; then
    dry "build $BUILD_DIR, runs $R, domain $DOMAIN, code $CODE"
    return 0
  fi
  [ -f "$BUILD_DIR/local_setup.bash" ] || { echo "no build at $BUILD_DIR"; return 1; }
  mkdir -p "$R" || return 1
  setup_env || return 1
  trap on_signal INT TERM
  log "== $KIND start $(date -Is) code $CODE build $BUILD_DIR params $PARAMS_SRC domain $DOMAIN partition $GZ_PARTITION"
}
