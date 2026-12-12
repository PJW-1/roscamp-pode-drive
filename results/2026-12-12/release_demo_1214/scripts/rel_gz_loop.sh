# rel_gz.sh가 읽는 장면 큐(시험 tests/test_rel_gz_loop.sh). 부르는 쪽이 scene_do(장면 하나, 끝 코드 0 · 4 · 5 · 3 · 1)와 say를 준다.
# run_scenes <장면 ...>: 차례로 scene_do를 부르고 마지막으로 본 장면의 끝 코드를 전역 st에 둔다.
#   0 합격 · 5 간헐: 다음 장면으로 간다.
#   4 불합격 · 3 판정 불가: REL_GZ_ON_FAIL=stop(기본, README 0.3)이면 멈추고, continue면 기록하고 다음 장면으로 간다
#     (12-12 15:00 사용자 규칙 "결과마다 합격 · 불합격 그대로 기록하고 끝까지 돈다", README 0.9). 판정은 바뀌지 않는다:
#     장면 판정 파일은 그대로 남고 rel_gz_judge.py final이 모든 장면을 읽는다.
#   그 밖(1 판을 돌 수 없음 등): 두 경우 모두 멈춘다.
# 함수 끝 코드: 0 큐를 돌았음, 1 REL_GZ_ON_FAIL 값이 틀림(장면을 하나도 돌지 않음)
run_scenes() {
  local item mode=${REL_GZ_ON_FAIL:-stop}
  case $mode in stop|continue) ;; *) say "REL_GZ_ON_FAIL must be stop or continue (got '$mode')"; return 1 ;; esac
  st=0
  for item in "$@"; do
    scene_do "$item"; st=$?
    case $st in
      0|5) ;;
      4|3)
        local what=$([ "$st" = 4 ] && echo "same failure twice" || echo "undetermined")
        if [ "$mode" = continue ]; then say "$item: $what: recorded, next scene (REL_GZ_ON_FAIL=continue)"
        else say "$item: $what: stop"; break; fi ;;
      *) say "$item: could not run (rc=$st): stop"; break ;;
    esac
  done
  return 0
}
