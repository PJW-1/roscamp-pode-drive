#!/usr/bin/env bash
# run_cs.sh: clean_share H4 판 하나(번호 N = 1 ~ 3)를 돈다. 판정은 cs_judge.py(세 판을 모두 돈 뒤).
# 장면은 ../../2026-12-11/narrow_gap_costmap/scripts/h4/run_h4.sh와 같다(운반 pode1 · pode2 + 청소 pode3, gz_v7, 출고 8건 +
# 청소 한 바퀴, sim_dock_stub, cleaner_follow_wall:=false, headless, 같은 bag 토픽, 같은 판 끝 조건 · 한도 25분 · 메모리 1500 MB 멈춤).
# 판 루프(one)는 run_h4.sh의 one()을 옮겨 왔다(run_h4.sh는 launch 인자와 파라미터 사본을 바꿀 수 없어서. 12-12 run_tuck_d.sh와 같은 방식).
# 잠금 · 가드 · precheck · ROS 환경은 run_h4.sh와 같은 common.sh(heavy_check · gz_guard.sh · precheck · ros_env)를 source해 쓴다.
# run_h4.sh와 다른 것:
#   - 설치본 GZ_INSTALL(꼭 줌, colcon install 폴더). 판 앞에 그 설치본의 fleet_core.common.params.FleetParams에
#     clean_share 필드가 있는지 보고, 없으면 멈춘다(make_params.py 끝 코드 3)
#   - 관제 파라미터: 설치본 fleet_params.yaml에서 clean_share: true(있으면 값만, 없으면 끝에 더함), clean_max_laps 0 → 1
#     (run_h4.sh H4_CLEAN_MAX_LAPS 기본과 같음)만 바꾼 사본 <판 폴더>/cs_fleet_params.yaml을 fleet_params_file로 준다
#   - launch에 cleaner_plan_keep:=false를 더 준다(청소 로봇만 Nav2 길 유지 끔)
#   - 도메인 CS_DOMAIN(기본 95, common.sh domain_ok의 70 ~ 99만), 칸 1(~/ros2camp/.heavy_run.lock)만
#   - 판 폴더 R/run<N>(R 기본 ~/gz_runs/clean_share_h4_2026-12-13). 한 번 부르면 한 번만 돈다(무효면 INVALID를 쓰고 끝 코드 3,
#     같은 번호로 다시 부르면 무효 판 폴더를 옆으로 옮기고 다시 돈다). DONE이 있는 판(유효)은 다시 돌지 않는다
#   - 판 폴더에 cs_meta.json(도구 커밋, 설치본 .built_head, 파라미터 파일 sha256, launch 인자, 도메인 · 파티션)
# 사용(WSL):
#   HEAVY_SLOT_ONLY=1 ~/ros2camp/heavy_slot.sh env HEAVY_LOCK_HELD=1 GZ_INSTALL=<install> bash run_cs.sh <N>
#   GZ_INSTALL=<install> bash run_cs.sh --dry-run <N>     (잠금 · Gazebo 없이 설정만 본다)
# 끝 코드: 0 판이 돌고 유효, 3 판이 돌았으나 무효(같은 번호로 다시), 1 설정 · 잠금 · precheck · 가드 멈춤
MY=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
NGC=$(cd "$MY/../../2026-12-11/narrow_gap_costmap/scripts" && pwd) || { echo "no narrow_gap_costmap/scripts next to this folder"; exit 1; }
DRY=0
[ "${1:-}" = --dry-run ] && { DRY=1; shift; }
N=${1:-}
case $N in 1|2|3) ;; *) echo "usage: run_cs.sh [--dry-run] <N = 1|2|3>"; exit 1 ;; esac
R=${R:-$HOME/gz_runs/clean_share_h4_2026-12-13}
BUILD_DIR=${GZ_INSTALL:-}
export BUILD_DIR
# shellcheck disable=SC1091
. "$NGC/common.sh"
DOMAIN=${CS_DOMAIN:-95}
SLOT1=$HOME/ros2camp/.heavy_run.lock
LIMIT_S=1500  # run_h4.sh와 같다
SUMMARY_WAIT_S=120
JUDGE=$NGC/h4/h4_judge.py
OUT=$R
LOG=$OUT/run_cs.log
RUN=$OUT/run$N
PARAMS=$RUN/cs_fleet_params.yaml
LAUNCH_FIXED=(layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none fleet_record:=true
              cleaner_follow_wall:=false cleaner_plan_keep:=false)
TOPICS=(/central/events /pode1/state /pode2/state /pode3/state
        /pode1/move_plan /pode2/move_plan /pode3/move_plan
        /pode1/plan_kept /pode2/plan_kept /pode3/plan_kept /pode1/plan /pode2/plan /pode3/plan
        /pode1/global_costmap/costmap /pode2/global_costmap/costmap /pode3/global_costmap/costmap
        /pode1/global_costmap/costmap_updates /pode2/global_costmap/costmap_updates /pode3/global_costmap/costmap_updates
        /pode1/local_costmap/costmap /pode2/local_costmap/costmap /pode3/local_costmap/costmap
        /pode1/scan /pode2/scan /pode3/scan /tf /tf_static
        /pode1/tf /pode2/tf /pode3/tf /pode1/tf_static /pode2/tf_static /pode3/tf_static
        /pode1/sim/truth /pode2/sim/truth /pode3/sim/truth
        /pode1/amcl_pose /pode2/amcl_pose /pode3/amcl_pose
        /pode1/cmd_vel /pode2/cmd_vel /pode3/cmd_vel)

slot_ok() {
  [ "${HEAVY_SLOT_ONLY:-}" = 1 ] || { echo "HEAVY_SLOT_ONLY=1 is not set: this runner takes slot 1 only"; return 1; }
  [ "$(readlink -f "$HEAVY_LOCK")" = "$(readlink -f "$SLOT1")" ] || { echo "HEAVY_LOCK=$HEAVY_LOCK is not slot 1 ($SLOT1)"; return 1; }
}
band_ok() {  # run_h4.sh와 같다: H4 켬 판은 설치본 기본 clean_band_from_plan이 True여야 한다
  local band
  band=$(python3 -c "import fleet_core.common.params as p; print(p.load_params().clean_band_from_plan)" 2>&1)
  [ "$band" = True ] || { say "installed default clean_band_from_plan is not True ($band): stop"; return 1; }
}
launch_args_known() {  # 설치본 gz.launch.py에 쓰는 인자 이름이 모두 있는가(launch를 띄우지 않고 파일에서 찾는다. ros_env 뒤)
  local f a name miss=0 prefix
  prefix=$(ros2 pkg prefix fleet_gz_sim 2>/dev/null)
  case $prefix in "${BUILD_DIR%/}"/*) ;; *) echo "fleet_gz_sim prefix '$prefix' is not inside $BUILD_DIR"; return 1 ;; esac
  f=$prefix/share/fleet_gz_sim/launch/gz.launch.py
  [ -f "$f" ] || { echo "no $f"; return 1; }
  for a in "${LAUNCH_FIXED[@]}" fleet_params_file:=x result_dir:=x; do
    name=${a%%:=*}
    grep -q "\"$name\": (" "$f" || { echo "launch arg UNKNOWN in $f: $name"; miss=1; }
  done
  return $miss
}
params_src() { python3 -c "from fleet_core.common.params import DEFAULT_PARAMS; print(DEFAULT_PARAMS)"; }
core_in_build() {  # 가져오는 fleet_core가 지정 설치본 안의 것인가(ros_env 뒤)
  local f
  f=$(python3 -c "import fleet_core; print(fleet_core.__file__)" 2>/dev/null)
  case $f in "${BUILD_DIR%/}"/*) return 0 ;; *) echo "fleet_core '$f' is not inside $BUILD_DIR"; return 1 ;; esac
}
# make_params <만들 파일>: 0 만듦, 3 설치본에 clean_share 필드 없음, 4 설치본 밖의 fleet_core, 그 밖 실패
make_params() { core_in_build || return 4; python3 "$MY/make_params.py" "$(params_src)" "$1"; }

if [ "$DRY" = 1 ]; then
  LOG=/dev/null
  bash -n "$0" && echo "syntax ok"
  slot_ok && echo "slot ok: $HEAVY_LOCK" || echo "slot: not held now (needs HEAVY_SLOT_ONLY=1 via heavy_slot.sh at run time)"
  need_build && echo "build ok: $BUILD_DIR" || exit 1
  domain_ok "$DOMAIN" && echo "domain ok: $DOMAIN" || exit 1
  ros_env "$DOMAIN" "cs1213_dry_$$" || exit 1
  [ -f "$JUDGE" ] && [ -f "$MY/cs_judge.py" ] && echo "tools ok"
  launch_args_known && echo "launch args ok: ${LAUNCH_FIXED[*]} fleet_params_file result_dir" || exit 1
  band_ok && echo "installed clean_band_from_plan: True" || exit 1
  tmp=$(mktemp -d)
  make_params "$tmp/cs_fleet_params.yaml"; prc=$?
  rm -rf "$tmp"
  [ $prc = 0 ] || { echo "params: refuse (rc=$prc, 3 = no clean_share field in the install)"; exit 1; }
  echo "would run: ros2 launch fleet_gz_sim gz.launch.py ${LAUNCH_FIXED[*]} fleet_params_file:=$PARAMS result_dir:=$RUN"
  echo "would record ${#TOPICS[@]} topics into $RUN/bag"
  exit 0
fi

stop_group() {  # $1 = pgid (run_h4.sh와 같다)
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for _ in $(seq 1 30); do kill -0 -- "-$1" 2>/dev/null || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
stop_launch() {  # run_h4.sh와 같다: launch에만 SIGINT, 60 s 안에 안 끝나면 묶음 전체
  [ -n "$lpid" ] || return 0
  kill -INT "$lpid" 2>/dev/null
  for _ in $(seq 1 60); do kill -0 "$lpid" 2>/dev/null || return 0; sleep 1; done
  echo "[$(basename "$1")] launch still alive 60 s after SIGINT: stopping the whole group" | tee -a "$1/run_meta.txt"
  stop_group "$lpid"
}

write_meta() {  # $1 = 판 폴더. 도구 커밋 · 설치본 커밋 · 파라미터 해시 · launch 인자
  python3 - "$1" "$MY" "$BUILD_DIR" "$(params_src)" "$DOMAIN" "$GZ_PARTITION" "$N" "${LAUNCH_FIXED[@]}" <<'PY'
import hashlib, json, subprocess, sys
from pathlib import Path
run, my, install, src, domain, part, n, *fixed = sys.argv[1:]
run = Path(run)
def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def git(*a):
    r = subprocess.run(["git", "-C", my, *a], capture_output=True, text=True)
    return r.stdout.strip() if r.returncode == 0 else None
built = Path(install) / ".built_head"
import fleet_core.common.params as p
meta = {"run": int(n), "domain": int(domain), "partition": part,
        "tool_commit": git("rev-parse", "HEAD"), "tool_dirty": bool(git("status", "--porcelain", "--", ".")),
        "install": install, "install_built_head": built.read_text().strip() if built.is_file() else None,
        "fleet_core_params_module": p.__file__,
        "params_source": src, "params_source_sha256": sha(src),
        "params_file": str(run / "cs_fleet_params.yaml"), "params_sha256": sha(run / "cs_fleet_params.yaml"),
        "launch_args": [*fixed, f"fleet_params_file:={run / 'cs_fleet_params.yaml'}", f"result_dir:={run}"]}
(run / "cs_meta.json").write_text(json.dumps(meta, indent=1), encoding="utf-8")
print(json.dumps(meta))
PY
}

one() {  # $1 = 판 폴더. 0 판이 끝남, 1 파라미터, 5 precheck, 75 가드 (run_h4.sh one()과 같은 순서)
  local out=$1 t0 avail f now ships lap done_at sum_at rc fn ms0 ms1
  rm -rf "$out"; mkdir -p "$out"
  cd "$out" || return 1
  make_params "$PARAMS" > "$out/params_check.txt" 2>&1 || { say "params copy failed: $(tail -n 2 "$out/params_check.txt")"; return 1; }
  precheck "$DOMAIN" > "$out/precheck.txt" 2>&1 || { say "precheck failed: $(tail -n 1 "$out/precheck.txt")"; return 5; }
  gz_guard_pre || { say "guard pre failed rc=$?"; return 75; }
  ms0=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
  t0=$(date +%s)
  # "domain=<n> " 꼴은 g4_judge.run_h4가 본다
  echo "[$(basename "$out")] start $(date -Is) clean_share build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION slot=$HEAVY_LOCK" | tee "$out/run_meta.txt"
  write_meta "$out" >> "$out/run_meta.txt" 2>&1 || { say "cannot write cs_meta.json"; gz_guard_post > /dev/null 2>&1; return 1; }
  cat "$out/params_check.txt" >> "$out/run_meta.txt"
  setsid ros2 launch fleet_gz_sim gz.launch.py "${LAUNCH_FIXED[@]}" fleet_params_file:="$PARAMS" \
      result_dir:="$out" > "$out/launch.log" 2>&1 &
  lpid=$!
  setsid ros2 bag record -o "$out/bag" -s mcap "${TOPICS[@]}" > "$out/bag.log" 2>&1 &
  bpid=$!
  echo "# t_s mem_available_mb" > "$out/mem.txt"
  done_at=; sum_at=
  while kill -0 $lpid 2>/dev/null; do
    now=$(date +%s)
    avail=$(awk '/MemAvailable/ {print int($2/1024)}' /proc/meminfo)
    echo "$(( now - t0 )) $avail" >> "$out/mem.txt"
    if [ "$avail" -lt 1500 ]; then
      echo "[$(basename "$out")] MEMSTOP MemAvailable ${avail} MB" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    if [ $(( now - t0 )) -ge "$LIMIT_S" ]; then
      echo "[$(basename "$out")] stop at the ${LIMIT_S} s limit" | tee -a "$out/run_meta.txt"
      stop_launch "$out"; break
    fi
    if [ -e "$out/summary.json" ]; then
      [ -n "$sum_at" ] || { sum_at=$now; echo "[$(basename "$out")] scenario finished (summary.json) at $(( now - t0 ))s" | tee -a "$out/run_meta.txt"; }
      if [ $(( now - sum_at )) -ge 30 ]; then
        echo "[$(basename "$out")] stop: launch still running 30 s after summary.json" | tee -a "$out/run_meta.txt"
        stop_launch "$out"; break
      fi
    fi
    f=$out/fleet_record.jsonl
    if [ -z "$sum_at" ] && [ -e "$f" ]; then
      ships=$(grep -c '"status": "SHIPPED"' "$f"); lap=$(grep -c '"code": "CLEAN_LAP_DONE"' "$f")
      if [ "$ships" -ge 8 ] && [ "$lap" -ge 1 ]; then
        [ -n "$done_at" ] || done_at=$now
        if [ $(( now - done_at )) -ge $(( 20 + SUMMARY_WAIT_S )) ]; then
          echo "[$(basename "$out")] stop: ships $ships, laps $lap, no summary.json $(( 20 + SUMMARY_WAIT_S )) s after" | tee -a "$out/run_meta.txt"
          stop_launch "$out"; break
        fi
      fi
    fi
    sleep 2
  done
  wait $lpid; rc=$?
  echo "[$(basename "$out")] launch exit $rc after $(( $(date +%s) - t0 ))s $(date -Is)" | tee -a "$out/run_meta.txt"
  ms1=$(find "$GZ_GUARD_DIR" -maxdepth 1 -name 'memstop_*' 2>/dev/null | wc -l)
  [ "$ms1" -gt "$ms0" ] && echo "[$(basename "$out")] MEMSTOP by the guard watcher (memstop files $ms0 -> $ms1)" | tee -a "$out/run_meta.txt"
  kill -0 -- "-$lpid" 2>/dev/null && echo "[$(basename "$out")] processes left in the launch group after launch ended: stopping them" | tee -a "$out/run_meta.txt"
  stop_group $bpid
  stop_group $lpid
  for fn in summary.json safety.json events.csv fleet_check.json; do
    if [ -s "$out/$fn" ]; then echo "[$(basename "$out")] file $fn ok"; else echo "[$(basename "$out")] file $fn MISSING"; fi
  done | tee -a "$out/run_meta.txt"
  echo "[$(basename "$out")] pode_fsm ends: died $(grep -cE 'pode_fsm_node-[0-9]+\]: process has died' "$out/launch.log"), finished cleanly $(grep -cE 'pode_fsm_node-[0-9]+\]: process has finished cleanly' "$out/launch.log")" | tee -a "$out/run_meta.txt"
  lpid=""; bpid=""
  sleep 5
  gz_guard_post >> "$out/run_meta.txt" 2>&1 || echo "guard post failed" >> "$out/run_meta.txt"
  cd "$OUT" || return 1
  [ -e "$GZ_GUARD_DIR/STOP" ] && return 75
  return 0
}

heavy_check || exit 1
slot_ok || exit 1
need_build || exit 1
mkdir -p "$OUT"
guard_on
lpid=""; bpid=""
trap 'stop_group "$bpid"; [ -n "$lpid" ] && kill -0 "$lpid" 2>/dev/null && stop_launch "${RUN:-$R}"; gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "cs1213_$$" || exit 1
band_ok || exit 1
launch_args_known || { say "launch args not in the install: stop"; exit 1; }

if [ -e "$RUN/DONE" ]; then
  say "run$N is valid (DONE) already: not run again. Move $RUN aside yourself to redo it"; exit 1
fi
if [ -e "$RUN" ]; then
  move_aside "$RUN" "$( [ -e "$RUN/INVALID" ] && echo invalid || echo aborted )" || { say "cannot move run$N aside: stop"; exit 1; }
  say "run$N earlier folder moved aside"
fi
say "run$N start: build=$BUILD_DIR domain=$DOMAIN slot=$HEAVY_LOCK partition=$GZ_PARTITION chain=$GZ_CHAIN"
one "$RUN"; rc=$?
[ $rc = 0 ] || { say "run$N stopped (rc=$rc: 1 params, 5 precheck, 75 guard)"; exit 1; }
# 무효 검사는 run_h4.sh와 같은 h4_judge.py --check(가드 감시자 멈춤 포함)
check=$(python3 "$JUDGE" --check "$RUN" 2>"$RUN/check.err"); crc=$?
say "run$N check rc=$crc $check"
if [ $crc = 0 ]; then
  date -Is > "$RUN/DONE"; say "run$N valid"; exit 0
fi
echo "$check" > "$RUN/INVALID"
say "run$N invalid: rerun with the same number (bash run_cs.sh $N)"
exit 3
