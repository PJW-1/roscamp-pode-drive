#!/usr/bin/env bash
# G2 다시 판(19시 사용자 지시 A-1 ~ 3 고친 뒤): 합친 트리 + fix/zoneworld-dock-front-2026-12-11.
#   bash g2b.sh <커밋>   (브랜치 test/team-sync-g2b-2026-12-11의 끝)
# 첫 G2의 merged 사본(~/gg_build/s1211/merged/src, a058afed에서 깨끗이 빌드)을 그 커밋으로 옮기고, 바뀐 패키지만
# 작은 빌드(INCR, 두 칸이 찬 동안의 규칙)로 다시 빌드한 뒤 merged 전체 시험만 다시 돈다. main · team 결과는 첫 판 그대로.
# 첫 판 결과는 merged/out_first, rerun_first로 옮겨 둔다. 시험은 nice 19. 12-11 19:58부터는 셈하는 Gazebo 판이 도는 동안
# 칸 밖 무거운 일을 하지 않기로 했으므로(창 3과 합의) Gazebo가 쉴 때 돌린다.
S=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
B=$HOME/gg_build/s1211; M=$B/merged; SRC=$M/src; SHA=$1
INCR="fake_robots fleet_core fleet_gz_sim pode_fsm pode_nav_config"
log() { echo "$(date -Is) $*" | tee -a "$B/g2b.log"; }
[ -n "$SHA" ] || { echo "usage: g2b.sh <commit>"; exit 2; }
[ -d "$M/out_first" ] || mv "$M/out" "$M/out_first" || exit 3
# 바탕 빌드는 첫 G2의 깨끗한 빌드(a058afed, INCR 없음)여야 한다. 다른 커밋을 증분 빌드한 적이 있으면 INCR 밖 패키지에 옛 산출물이 남는다
head -1 "$M/out_first/env.txt" | grep -q "sha a058afed" && ! grep -q "incr " "$M/out_first/env.txt" \
  || { log "merged/out_first is not the clean a058afed build: stop"; exit 3; }
[ ! -e "$M/incr_done" ] || [ "$(cat "$M/incr_done")" = "$SHA" ] \
  || { log "merged was already incrementally built for $(cat "$M/incr_done"): clean-build it first"; exit 3; }
[ -d "$B/rerun_first" ] || mv "$B/rerun" "$B/rerun_first"
# 다시 판의 다시 돌기 결과는 이번 실행 것만 쓴다(앞 실행이 남긴 것은 옮겨 둔다)
[ -n "$(ls -A "$B/rerun" 2>/dev/null)" ] && mv "$B/rerun" "$B/rerun_b_$(date +%H%M%S)"
mkdir -p "$B/rerun" "$M/out"
git -C "$SRC" fetch -q origin && git -C "$SRC" checkout -q -f "$SHA" || { log "checkout $SHA failed"; exit 3; }
# 바뀐 패키지가 INCR과 같은지 본다(빠진 패키지가 있으면 옛 빌드로 시험하게 된다)
chg=$(cd "$SRC" && git diff --name-only a058afedb HEAD | grep -v '^results/\|^docs/' | while read -r f; do
  d=$(dirname "$f"); while [ "$d" != . ] && [ ! -f "$d/package.xml" ]; do d=$(dirname "$d"); done
  [ -f "$d/package.xml" ] && sed -n 's:.*<name>\(.*\)</name>.*:\1:p' "$d/package.xml" | head -1; done | sort -u | tr '\n' ' ')
log "head $(git -C "$SRC" rev-parse HEAD) changed packages: $chg"
for p in $chg; do case " $INCR " in *" $p "*) ;; *) log "changed package $p is not in INCR: stop"; exit 3 ;; esac; done
log "small build start (INCR=$INCR)"
echo "$SHA" > "$M/incr_done"
INCR=$INCR TEST_NICE=19 bash "$S/full_tests.sh" merged 33 "$SHA" > "$B/full_merged_b.out" 2>&1
log "full merged rc=$? $(head -1 "$M/out/summary.txt")"
nice -n 19 bash "$S/slf_alt.sh" > "$B/slf_alt_b.out" 2>&1; log "slf_alt rc=$?"
python3 "$S/compare.py" "$B" > "$B/compare_b.txt" 2>&1; log "compare rc=$?"
log end
