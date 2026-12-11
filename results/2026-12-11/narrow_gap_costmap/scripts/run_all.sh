#!/usr/bin/env bash
# 좁은 틈 costmap 회귀 판(2026-12-11, 집 PC WSL): 네 장면을 각 N판(기본 3) 차례로. Gazebo는 한 번에 하나, headless.
#   g4    운반 왕복(gz_v7 주문 8건)            g4/run_g4.sh        도메인 76   판정 g4/judge_gz.py
#   h4    H4 장면(운반 2 + 청소 1, H4 켬)      h4/run_h4.sh        도메인 77   판정 h4/h4_judge.py
#   lap   청소 한 바퀴(rotate-safe lap, 칸 main) lap/run_cell.sh     도메인 78   판정 lap/rs_judge.py
#   cart  옆면 카트 RPP + NavFn                cart/run_cart.sh    도메인 79   판정 cart/gz_summary.py
# 사용(WSL, 무거운 작업 잠금은 부르는 사람이 바깥에서 쥔다):
#   flock ~/ros2camp/.heavy_run.lock env HEAVY_LOCK_HELD=1 BUILD_DIR=<install> bash run_all.sh
# 환경 변수: BUILD_DIR(꼭), R(기본 ~/gz_runs/ngc1211), N(기본 3), SCENES(기본 "g4 h4 lap cart"),
#   SRC_ROOT · GZ_CHECK_INSTALL(cart 설치 확인), CODE(run_meta에 적을 커밋), HEAVY_LOCK, W6_ENV
# 장면 하나가 설정 · precheck · 가드로 멈추거나(끝 코드 1 · 2) 판정 못 함으로 끝나면(3) 큐를 멈춘다. 그 밖에는 regress.py로
# 장면을 판정해 원래 기준 불합격(4) · 판정 불가(3)면 멈추고, 시간 · 덮음 허용 범위만 넘으면(5) 다음 장면으로 간다.
# 끝에 summary.py가 R/summary.md(네 장면 판 결과와 기존 값)를 쓴다. 기록 R/run_all.log, 다 돈 큐는 R/QUEUE_DONE.
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
# shellcheck disable=SC1091
. "$S/common.sh"
N=${N:-3}
SCENES=${SCENES:-"cart lap g4 h4"}  # criteria.md: 짧은 장면부터
mkdir -p "$R"
LOG=$R/run_all.log
heavy_check || exit 1
need_build || exit 1
case $N in ''|*[!0-9]*) echo "N must be a number"; exit 2 ;; esac
export BUILD_DIR HEAVY_LOCK_HELD
export GZ_CHAIN=ngc1211_$$ GZ_GUARD_DIR=$R/guard
guard_on
[ -e "$GZ_GUARD_DIR/STOP" ] && { say "guard STOP is there from an earlier queue: $(cat "$GZ_GUARD_DIR/STOP") (look and remove it)"; exit 2; }
rm -f "$R/QUEUE_DONE"
say "queue start: scenes '$SCENES' N=$N build=$BUILD_DIR runs=$R chain=$GZ_CHAIN"
RCS=""
for s in $SCENES; do
  say "scene $s start"
  case $s in
    g4) bash "$S/g4/run_g4.sh" "$N" ;;
    h4) bash "$S/h4/run_h4.sh" "$N" ;;
    lap) RUNS_DIR=$R/lap DOMAIN=78 GZ_LOCK=$R/lap/gz.lock CODE=${CODE:-unknown} bash "$S/lap/run_cell.sh" lap main "$N" ;;
    cart) bash "$S/cart/run_cart.sh" "$N" ;;
    *) say "unknown scene $s"; exit 2 ;;
  esac
  rc=$?
  gz_guard_post >> "$LOG" 2>&1
  say "scene $s end rc=$rc"
  RCS="$RCS $s=$rc"
  # 끝 코드 3은 장면 실행기가 판정 못 함(무효 판 세 번 · 끝나지 않은 launch 등)으로 끝난 것이다: 남은 판정 파일로 넘어가지 않는다
  if [ "$rc" = 1 ] || [ "$rc" = 2 ] || [ "$rc" = 3 ] || [ -e "$GZ_GUARD_DIR/STOP" ]; then
    say "scene $s could not run or is undetermined (rc=$rc) or guard STOP: stop the queue"
    python3 "$S/summary.py" "$R" > "$R/summary.md" 2>> "$LOG"
    exit 3
  fi
  # criteria.md: 옆면 카트 판 전 첫 계획 확인 미통과(cart 끝 코드 7)는 회귀를 멈춘다(판정 불가, 병합 안 함)
  if [ "$s" = cart ] && [ "$rc" = 7 ]; then
    say "cart first-plan check did not pass: stop the queue"
    python3 "$S/summary.py" "$R" > "$R/summary.md" 2>> "$LOG"
    exit 7
  fi
  # 장면 판정(criteria.md 1 · 2절): 원래 기준 불합격(4)이나 판정 불가(3)면 큐를 멈춘다.
  # 시간 · 덮음 허용 범위만 넘으면(5) 옛 main 판과 견줘야 하므로 다음 장면으로 간다
  python3 "$S/regress.py" "$R" --scene "$s" --json "$R/regress_$s.json" >> "$LOG" 2>&1
  jrc=$?
  say "scene $s regress rc=$jrc"
  RCS="$RCS($jrc)"
  if [ "$jrc" = 4 ] || [ "$jrc" = 3 ]; then
    say "scene $s failed the original criteria or is undetermined (regress rc=$jrc): stop the queue"
    python3 "$S/summary.py" "$R" > "$R/summary.md" 2>> "$LOG"
    exit 4
  fi
done
python3 "$S/summary.py" "$R" > "$R/summary.md" 2>> "$LOG"
say "queue done:$RCS -> $R/summary.md"
echo "$(date -Is) build $BUILD_DIR scenes:$RCS" > "$R/QUEUE_DONE"
