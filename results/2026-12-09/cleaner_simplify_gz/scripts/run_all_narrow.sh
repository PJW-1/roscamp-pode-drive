#!/usr/bin/env bash
# 좁은 곳 판 묶음(2026-12-09). 순서: fleet8 main_1, fleet8 keep_1~3, fleet8 main_2, fleet8 keep_4~5, p3park keep_1~5.
# 판마다 run_narrow.sh를 부르고(이미 있는 판 폴더는 건너뜀), 끝에서 한 번 판정한다. 환경 변수는 run_narrow.sh와 같다.
# gz.lock은 장면(fleet8 7판, p3park 5판) 단위로 쥐고, 장면이 끝나면 놓은 뒤 PASS_S(기본 90 s) 쉬어 다른 세션에 차례를 준다.
# 끝 코드: 1 설정 · precheck 멈춤이면 그 자리에서 1, 그 밖은 끝 판정(narrow_judge.py)의 끝 코드, 판정이 0이면 3(판정 못 한 이름) 또는 0.
HERE=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
PLAN=("fleet8 main 1 1" "fleet8 keep 3 1" "fleet8 main 1 2" "fleet8 keep 2 4" "p3park keep 5 1")
RUN_NARROW_LIB=1 . "$HERE/run_narrow.sh"
[ -n "$DRY_RUN" ] || mkdir -p "$R" || exit 1
status=0; cur=""
for item in "${PLAN[@]}"; do
  sc=${item%% *}
  if [ -z "$DRY_RUN" ] && [ "$sc" != "$cur" ]; then
    if [ -n "$cur" ]; then batch_unlock; sleep "${PASS_S:-90}"; fi
    batch_lock || exit 1; cur=$sc
  fi
  # shellcheck disable=SC2086
  NO_JUDGE=1 bash "$HERE/run_narrow.sh" $item; rc=$?
  [ $rc = 1 ] || [ $rc = 2 ] && exit $rc
  # 자식이 잠금을 놓고 기다리다 끝났으면 다음 판 전에 다시 쥔다
  [ -n "$DRY_RUN" ] || lock_regain "[narrow $sc]"
  [ $rc = 3 ] && status=3
done
[ -n "$DRY_RUN" ] && exit 0
batch_unlock
setup_env || exit 1
judge_all; jrc=$?
log "== run_all_narrow end $(date -Is)"
[ $jrc != 0 ] && exit $jrc
exit $status
