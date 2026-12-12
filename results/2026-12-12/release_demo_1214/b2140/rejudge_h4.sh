#!/usr/bin/env bash
# README 0.12 판 뒤 도구 고침: b2140/ngc/h4/h4_judge.py 사본은 저장소 뿌리를 자기 위치에서 세어
# results/2026-12-02/cleaner_h4/gz/analyze_h4.py를 찾는데, 키트 안 사본은 깊이가 달라 import가 실패한다(r6pk0 판정 불가).
# 판정기는 release 트리 원본과 바이트까지 같으므로, 원본 자리의 같은 판정기로 r6pk0 판 하나를 다시 판정한다.
# 판 · 기준은 바꾸지 않는다: h4_judge → rel_gz_judge.py run h4 → b_judge.py run r6pk0 차례는 run_b.sh와 같다.
#   MSYS_NO_PATHCONV=1 wsl -e bash <이 스크립트> <판 번호 1|2>
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
KIT=$(cd "$S/.." && pwd)
i=$1
case $i in 1|2) ;; *) echo "usage: rejudge_h4.sh <1|2>"; exit 1 ;; esac
ROOT=${ROOT:-$HOME/gz_runs/r1214/b2140}
BUILD_DIR=${BUILD_DIR:-$HOME/gg_build/r1214/release/src/install}
SRC=$(cd "$BUILD_DIR/.." && pwd) || exit 1
W6_ENV=${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}
HJ=$SRC/results/2026-12-11/narrow_gap_costmap/scripts/h4/h4_judge.py
cmp -s "$HJ" "$S/ngc/h4/h4_judge.py" || { echo "release tree h4_judge.py differs from the kit copy: stop"; exit 1; }
[ "$(cat "$ROOT/rel_commit.txt")" = "$(git -C "$SRC" rev-parse HEAD)" ] || { echo "build source is not the run commit: stop"; exit 1; }
d=$ROOT/r6pk0/h4/${i}_on
[ -e "$d/DONE" ] || { echo "no DONE in $d: stop"; exit 1; }
# run_b.sh가 이 판의 판정을 끝낸 뒤에만 돈다(DONE은 판정 전에 생긴다: 같은 파일을 겹쳐 쓰지 않게)
grep -q "r6pk0 run $i judged" "$ROOT/run_b.log" 2>/dev/null && [ -e "$ROOT/r6pk0_run$i.json" ] \
  || { echo "run_b.sh has not finished judging r6pk0 run $i yet: stop"; exit 1; }
[ -e "$d/judge_one.err" ] && mv "$d/judge_one.err" "$d/judge_one.err.kitcopy"
( # shellcheck disable=SC1090
  source "$W6_ENV" && source "$BUILD_DIR/local_setup.bash" && python3 "$HJ" "$d" ) > "$d/judge_one.jsonl" 2> "$d/judge_one.err"
echo "h4_judge rc=$? (release tree copy)"
j=$(python3 "$KIT/scripts/rel_gz_judge.py" run h4 "$d" 87) || { echo "rel_gz_judge error: $j"; exit 3; }
echo "$j" > "$ROOT/r6pk0_run$i.raw.json"
python3 "$S/b_judge.py" run r6pk0 "$ROOT/r6pk0_run$i.raw.json" "$d" > "$ROOT/r6pk0_run$i.json" || { echo "b_judge error"; exit 3; }
echo "$(date '+%F %T') r6pk0 run $i rejudged: $(cat "$ROOT/r6pk0_run$i.json")" | tee -a "$ROOT/rejudge.log"
# 종합을 늘 다시 쓴다(run_b.sh가 아직 돌면 끝에 같은 파일들로 다시 쓰고, 일찍 끝났어도 종합이 남는다).
# 끝 코드 0 · 3 · 4는 판정, 그 밖은 도구 오류다
python3 "$S/b_judge.py" final "$ROOT" --json "$ROOT/b_verdict.json" > "$ROOT/rejudge_final.txt"; frc=$?
tee -a "$ROOT/rejudge.log" < "$ROOT/rejudge_final.txt"
case $frc in 0|3|4) ;; *) echo "b_judge final error rc=$frc"; exit 3 ;; esac
