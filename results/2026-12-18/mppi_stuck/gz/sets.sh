# run.sh가 source한다: 묶음(p|r)의 스위치와 실물 프로필 검사. gz/test_sets.sh가 같은 함수를 시험한다
# 묶음의 스위치는 실물처럼 명령행 환경으로 준다(conf.sh가 프로필보다 앞세운다)
set_switches() {
  # 지우지(unset) 않고 빈 값으로 둔다: conf.sh는 빈 값도 명령행 값으로 지켜, 프로필의 NAV_PROGRESS_S=3.0 · MPPI_REGEN=0이 끼어들지 않는다
  export NAV_PROGRESS_S= MPPI_REGEN=
  case $1 in p) export NAV_PROGRESS_S=3.0 ;; r) export MPPI_REGEN=1 ;; esac
}
# 프로필의 로봇 쪽 스위치가 시뮬 인자와 같은지 볼 때 쓰는 글
profile_got() {
  echo "$NAV_CTL/${NAV_PLANNER:-}/${LOCAL_INFLATION:-}/$AISLE_FIRST$KEEP_TIMED$PLAN_FAIL_RETRY$RPP_CENTER$KEEPOUT_ESCAPE$CLEANER_NAV$POSE_HOLD$EKF$SCAN_DESKEW/$AMCL_ALPHA/${CLEANER_PLAN_KEEP:-}/$CLEAN_MAX_LAPS/${NAV_PROGRESS_S:-}/${MPPI_REGEN:-}"
}
profile_want() {
  echo "a3g///011111100/0.05//2/$([ "$1" = p ] && echo 3.0)/$([ "$1" = r ] && echo 1)"
}
