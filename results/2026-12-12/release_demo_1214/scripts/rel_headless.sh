#!/usr/bin/env bash
# release/demo-1214 회귀의 잠금 없는 몫(README 0절 R0 ~ R4). 12-11 사용자 지시대로 시험 · 헤드리스는 무거운 실행 잠금 없이
# nice -n 10으로 돈다. Gazebo(R5 ~ R7)는 rel_gz.sh가 칸 안에서 따로.
#   MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts/rel_headless.sh <REL 커밋>
# 차례: 사본(git clone --shared) → R1 빌드 → R0 프로필 → (R2 전체 시험 ‖ R4 수동 출고 세 경우) → R2 다시 돌기 → R3 팀 시나리오
#   → R3 실패 시나리오 기록용 다시 돌기 → headless_verdict.json(rel_judge.py headless).
# 경로는 모두 ~/gg_build/r1214 아래(~/gg_build/s1211은 건드리지 않는다). 도메인: 시험 39, G5 34 · 35 · 36, G3 100 ~.
# 끝 코드: 0 R0 ~ R4 모두 합격, 4 불합격 있음, 3 판정 불가 있음, 1 설정 문제
# ROS setup이 빈 변수를 읽으므로 set -u를 쓰지 않는다
REL=$1
[ -n "$REL" ] || { echo "usage: rel_headless.sh <release commit>"; exit 1; }
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
B=$HOME/gg_build/r1214
SRC=$B/release/src
REPO=/mnt/c/Users/pjw/ros2camp/pode-drive/.git
mkdir -p "$B"
exec 9> "$B/.rel_headless.lock"
flock -n 9 || { echo "another rel_headless.sh is running in $B"; exit 1; }
LOG=$B/rel_headless.log
log() { echo "$(date -Is) $*" | tee -a "$LOG"; }
log "start REL=$REL kit=$S"
# 앞 실행의 판정 파일이 이번 판정으로 읽히지 않게 먼저 지운다(이번 실행이 못 쓰면 판정 불가가 된다)
rm -f "$B"/r2.json "$B"/r3.json "$B"/r4.json "$B"/r2_plan.tsv "$B"/headless_verdict.json "$B"/rel_commit.txt
rm -rf "$B/scen_release" "$B/scen_release_rerun" "$B/r0" "$B/r0.out"

# 사본: 개인 저장소에서 git clone --shared 뒤 그 커밋(prep_tree.sh와 같음, 이름 release)
case $SRC in "$HOME"/gg_build/r1214/release/src) rm -rf "$SRC" ;; *) exit 1 ;; esac
mkdir -p "$(dirname "$SRC")"
git clone -q --shared --no-checkout "$REPO" "$SRC" || { log "clone failed"; exit 1; }
git -C "$SRC" -c core.autocrlf=false checkout -q --detach "$REL" || { log "checkout $REL failed"; exit 1; }
REL=$(git -C "$SRC" rev-parse HEAD)
echo "$REL" > "$B/rel_commit.txt"   # rel_judge.py final이 Gazebo 쪽 커밋과 견준다
log "release src $REL $(git -C "$SRC" ls-files | wc -l) files"
for f in tools/real_pode/transport_cleaner/demo_1214.conf tools/real_pode/transport_cleaner/test_fleet.sh \
         results/2026-12-11/narrow_gap_costmap/scripts/common.sh; do
  [ -e "$SRC/$f" ] || log "WARN release tree has no $f"
done

# R1 빌드
bash "$S/full_tests_rel.sh" build "$REL" > "$B/build.out" 2>&1; brc=$?
log "R1 build rc=$brc $(head -1 "$B/release/out/summary.txt" 2>/dev/null)"

# R0 프로필(빌드와 무관하게 돈다)
bash "$S/r0_profile.sh" "$SRC" "$B/r0" > "$B/r0.out" 2>&1; log "R0 rc=$? $(tail -1 "$B/r0/r0_summary.txt" 2>/dev/null)"

if [ "$brc" = 0 ]; then
  # R2 전체 시험(도메인 39)과 R4 수동 출고 세 경우(34 · 35 · 36)를 함께
  bash "$S/full_tests_rel.sh" test 39 "$REL" > "$B/full_release.out" 2>&1 &
  pt=$!
  rm -rf "$B/g5"
  bash "$S/g5_rel.sh" take_full 34 1 > "$B/g5_take_full.out" 2>&1 &
  g1=$!
  bash "$S/g5_rel.sh" lock 35 1 > "$B/g5_lock.out" 2>&1 &
  g2=$!
  bash "$S/g5_rel.sh" put_empty 36 1 > "$B/g5_put_empty.out" 2>&1 &
  g3=$!
  wait $g1 $g2 $g3
  log "R4 G5 done: $(cat "$B"/g5/*/verdict.txt 2>/dev/null | tr '\n' ' ')"
  wait $pt; log "R2 full tests rc=$?"
  # R2 다시 돌기: 알려진 실패 · 환경 실패 밖의 실패만 한 번씩
  rm -rf "$B/rerun"; mkdir -p "$B/rerun"
  (source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh >/dev/null 2>&1; python3 "$S/r2_judge.py" plan "$B/release/out" "$SRC") \
    > "$B/r2_plan.tsv" 2> "$B/r2_plan.err"
  log "R2 rerun plan rc=$? lines=$(grep -c . "$B/r2_plan.tsv")"
  while IFS=$'\t' read -r n label tgt _key; do
    [ -n "$n" ] || continue
    if [ "$tgt" = - ]; then log "R2 rerun $n $label: cannot run alone"; continue; fi
    bash "$S/rerun_rel.sh" "$label" "$tgt" "$n" >> "$B/rerun/rerun.out" 2>&1; log "R2 rerun $n $label $tgt rc=$?"
  done < "$B/r2_plan.tsv"
  python3 "$S/r2_judge.py" judge "$B/release/out" "$SRC" "$B/rerun" "$B/r2_plan.tsv" --json "$B/r2.json" > "$B/r2.out" 2>&1
  log "R2 judge rc=$? $(cat "$B/r2.out")"
  # R3 팀 시나리오
  bash "$S/scen_rel.sh" scen_release > "$B/scen.out" 2>&1; log "R3 scen rc=$?"
  python3 "$S/rel_judge.py" r3 "$B/scen_release" "$SRC" --json "$B/r3.json" > "$B/r3.out" 2>&1
  log "R3 judge rc=$? $(head -c 300 "$B/r3.out")"
  mapfile -t again < <(python3 -c 'import json,sys; print("\n".join(json.load(open(sys.argv[1]))["failed"]))' "$B/r3.json" 2>/dev/null)
  if [ "${#again[@]}" -gt 0 ] && [ -n "${again[0]}" ]; then
    # 실패한 시나리오는 원인을 가르려고 한 번 더 돈다(기록만, 판정은 첫 판)
    bash "$S/scen_rel.sh" scen_release_rerun "${again[@]}" > "$B/scen_rerun.out" 2>&1
    log "R3 record-only rerun of ${again[*]} rc=$? $(cat "$B"/scen_release_rerun/runs/*/verdict.txt 2>/dev/null | tr '\n' ' ')"
  fi
  python3 "$S/rel_judge.py" r4 "$B/g5" --json "$B/r4.json" > "$B/r4.out" 2>&1; log "R4 judge rc=$? $(cat "$B/r4.out")"
else
  log "R1 build failed: R2 · R3 · R4 not run"
fi
python3 "$S/rel_judge.py" headless "$B" > "$B/headless.out" 2>&1; hrc=$?
log "headless verdict rc=$hrc $(cat "$B/headless.out")"
log end
exit $hrc
