#!/usr/bin/env bash
# [12-13 dock_exit 사본] 키트 b2140/ngc/g4/run_g4.sh에서 G4_DOCK_FRONT 스위치를 G4_DOCK_EXIT=true로 바꿨다: 판마다 설치본
# fleet_params.yaml에서 dock_exit_replan만 true로 바꾼 사본을 만들어 fleet_params_file:=로 준다(dock_front는 시뮬 기본 true 그대로).
# 비어 있으면 원본과 같다. common.sh · judge_gz.py · 가드는 키트 것을 그대로 쓴다(HERE를 키트 g4 폴더로 둔다).
# G4 운반 왕복: v7 3대 cold start, gz_v7(주문 8건), sim_dock_stub:=true, 나머지 기본값. 판마다 judge_gz.py(기준 6개).
# 원본 results/2026-12-10/team_dev_sync/scripts/gz1.sh(판 하나). 바꾼 것: 빌드는 BUILD_DIR(local_setup.bash),
# 판 폴더 R/g4/run<번호>, 가드는 이 폴더 위의 gz_guard.sh, 판정 도구는 같은 폴더 judge_gz.py, 도메인 76, N판 차례로,
# 무효 판(judge 끝 코드 2: RTF < 0.9 또는 없음, 문서 0.5절 "run again")은 같은 번호로 두 번까지 다시.
# 사용(WSL, 무거운 작업 잠금 안): HEAVY_LOCK_HELD=1 BUILD_DIR=... [R=...] bash run_g4.sh [N=3] [첫 번호=1]
# 끝 코드: 0 N판 모두 판정(PASS · FAIL), 3 무효 세 번인 판이 있음, 1 설정 · precheck · 가드 멈춤
HERE=/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/b2140/ngc/g4
# shellcheck disable=SC1091
. "$HERE/../common.sh"
N=${1:-3}; FIRST=${2:-1}
DOMAIN=${G4_DOMAIN:-76}  # 두 칸에서 다른 창이 같은 도구를 쓸 때 G4_DOMAIN으로 바꾼다(70 ~ 99)
OUT=$R/g4
LOG=$OUT/run_g4.log
heavy_check || exit 1
need_build || exit 1
mkdir -p "$OUT"
guard_on
trap 'gz_guard_post > /dev/null 2>&1' EXIT
trap 'exit 130' INT TERM HUP
ros_env "$DOMAIN" "ngc_g4_$$" || exit 1

G4_DOCK_EXIT=${G4_DOCK_EXIT:-}
case $G4_DOCK_EXIT in ''|true) ;; *) echo "G4_DOCK_EXIT must be empty or true (got '$G4_DOCK_EXIT')"; exit 1 ;; esac
make_dx() {  # $1 판 폴더. dock_exit_replan만 true로 바꾸고, 진짜 load_params로 설치본과 다른 키가 그것뿐인지 본다
  local src p=$1/g4_fleet_params.yaml
  src=$(python3 -c "import fleet_core.common.params as m; print(m.DEFAULT_PARAMS)") || return 1
  sed -E "s/^dock_exit_replan: false( |\$)/dock_exit_replan: true\1/" "$src" > "$p" || return 1
  python3 - "$src" "$p" <<'PY'
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
a, b = asdict(load_params(sys.argv[1])), asdict(load_params(sys.argv[2]))
diff = {k: (a[k], b[k]) for k in a if a[k] != b[k]}
if diff != {"dock_exit_replan": (False, True)}:
    sys.exit(f"params copy differs from the installed default in more or other keys than dock_exit_replan false->true: {diff}")
print("params diff", diff)
PY
}

one() {  # $1 판 폴더. 끝 코드는 judge_gz.py(0 PASS, 1 FAIL, 2 무효), 5 precheck, 75 가드
  local RUN=$1 pargs=()
  mkdir -p "$RUN"
  if [ "$G4_DOCK_EXIT" = true ]; then
    make_dx "$RUN" > "$RUN/params_check.txt" 2>&1 || { echo "params copy check failed: $(tail -n 2 "$RUN/params_check.txt")" | tee -a "$RUN/env.txt"; return 5; }
    pargs=(fleet_params_file:="$RUN/g4_fleet_params.yaml")
  fi
  local ptry pre_ok=0
  # 무효 판 바로 뒤에는 앞 판 노드가 아직 꺼지는 중일 수 있다: 10 s 간격으로 여섯 번까지 다시 본다(common.sh precheck와 같음)
  for ptry in $(seq 1 "$PRECHECK_TRIES"); do
    {
      date -Is
      echo "build: $BUILD_DIR"
      echo "precheck topics:"; timeout 20 ros2 topic list 2>&1; echo "precheck topic list rc=$?"
      nvidia-smi --query-gpu=name,driver_version --format=csv 2>&1
      env | grep -E "GALLIUM|LIBGL|MESA|__GLX|DISPLAY|GZ_PARTITION|ROS_DOMAIN|ROS_AUTOMATIC|ROS_LOCALHOST" | sort
      free -m
    } > "$RUN/env.txt" 2>&1
    extra=$(sed -n '/^precheck topics:/,/^name, driver/p' "$RUN/env.txt" | grep '^/' | grep -vx '/parameter_events' | grep -vx '/rosout')
    # 토픽 목록이 실패(시간 초과 · 오류)하면 비었다고 볼 수 없다
    if ! grep -qx 'precheck topic list rc=0' "$RUN/env.txt"; then
      why="topic list failed on domain $DOMAIN"
    elif [ -n "$extra" ]; then
      why="domain $DOMAIN not empty: $extra"
    else
      pre_ok=1; break
    fi
    [ "$ptry" -lt "$PRECHECK_TRIES" ] || { echo "precheck: $why" | tee -a "$RUN/env.txt"; return 5; }
    echo "precheck try $ptry: $why, again in 10 s"; sleep 10
  done
  [ "$pre_ok" = 1 ] || { echo "precheck: did not pass (tries $PRECHECK_TRIES)" | tee -a "$RUN/env.txt"; return 5; }
  gz_guard_pre || { echo "guard pre failed rc=$?" | tee -a "$RUN/env.txt"; return 75; }
  date +%s > "$RUN/start"
  setsid timeout -s INT -k 60 25m ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true \
    gui:=false rviz:=none "${pargs[@]}" result_dir:="$RUN" > "$RUN/launch.log" 2>&1
  echo "launch rc=$?" > "$RUN/rc"
  date +%s >> "$RUN/start"
  gz_guard_post || echo "guard post rc=$?" >> "$RUN/rc"
  [ -e "$GZ_GUARD_DIR/STOP" ] && return 75
  python3 "$HERE/judge_gz.py" "$RUN" --json "$RUN/verdict.json" | tee "$RUN/verdict.txt"
  return "${PIPESTATUS[0]}"
}

status=0
say "g4 start: N=$N first=$FIRST build=$BUILD_DIR domain=$DOMAIN partition=$GZ_PARTITION chain=$GZ_CHAIN"
for i in $(seq "$FIRST" $((FIRST + N - 1))); do
  RUN=$OUT/run$i
  [ -e "$RUN/DONE" ] && { say "run$i done before, skip"; continue; }
  if [ -e "$RUN" ]; then
    move_aside "$RUN" aborted || { say "cannot move run$i aside: stop"; exit 1; }
    say "run$i unfinished folder moved aside"
  fi
  for try in 1 2 3; do
    say "run$i try $try start"
    one "$RUN"; rc=$?
    say "run$i try $try rc=$rc ($(tail -n 1 "$RUN/verdict.txt" 2>/dev/null))"
    case $rc in
      0|1)
         # 판정기 예외도 끝 코드 1이다: PASS · FAIL이 든 verdict.json이 있어야 판이 끝난 것이다
         if ! python3 -c 'import json, sys; sys.exit(json.load(open(sys.argv[1]))["verdict"] not in ("PASS", "FAIL"))' \
              "$RUN/verdict.json" 2>/dev/null; then
           say "run$i judge rc=$rc without a PASS/FAIL verdict.json: stop"; exit 1
         fi
         date -Is > "$RUN/DONE"; cat "$RUN/verdict.json" >> "$OUT/judge.jsonl"
         # criteria.md 멈춤 규칙: 실패한 판이 둘이면 이 장면은 이미 불합격이다. 남은 판을 돌지 않는다
         if [ "$(grep -c '"verdict": "FAIL"' "$OUT/judge.jsonl")" -ge 2 ]; then
           say "two failed runs: stop the scene"; say "g4 end status=4"; exit 4
         fi
         break ;;
      2) move_aside "$RUN" "invalid_$try" || { say "cannot move run$i aside: stop"; exit 1; }
         if [ "$try" = 3 ]; then
           say "run$i invalid 3 times: undetermined"; status=3
           echo "{\"scene\": \"g4\", \"run\": \"run$i\", \"verdict\": \"INVALID\", \"note\": \"invalid 3 times\"}" >> "$OUT/judge.jsonl"
         fi ;;
      *) say "run$i stopped (rc=$rc: 5 precheck, 75 guard)"; exit 1 ;;
    esac
  done
done
say "g4 end status=$status"
exit $status
