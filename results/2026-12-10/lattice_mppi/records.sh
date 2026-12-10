#!/usr/bin/env bash
# 라티스 4차 남은 기록 칸 7개와 참고 칸(시연 결정에 쓰지 않는 기록, 사용자 12-10): 두 잠금을 기다려 잡고 끝까지 쥔다.
#   4차 작업 트리 · 설치 · 사슬(../lattice_gz4/run_gz.sh, 4차 규칙) 그대로: 판정 칸 사슬(끝난 칸은 건너뜀) -> PART=ref.
#   판정 칸 사슬이 멈춰도 참고 칸은 돈다. 끝나면 두 잠금을 놓는다.
#   records.sh GZ4_OUT_DIR
# 환경 변수: GZ4_ROOT(4차 작업 트리, 기본 ~/ros2camp/wt/lattice-1209)
set -u
GZ4_OUT=$(readlink -f "${1:?GZ4_OUT_DIR}")
GZ4_ROOT=${GZ4_ROOT:-$HOME/ros2camp/wt/lattice-1209}
LOG=$GZ4_OUT/records_go.log
say() { echo "$(date '+%F %T') $*" | tee -a "$LOG"; }
say "두 잠금을 기다림(지금 쥔 일이 끝나기를 기다린다)"
exec 8>>"$HOME/ros2camp/.heavy_run.lock" 9>>"$HOME/ros2camp/academy_1207_pm/gz.lock"
flock 8 && flock 9 || { say "flock 실패"; exit 2; }
say "LOCKS TAKEN"
finish() { flock -u 8; flock -u 9; exec 8>&- 9>&-; say "LOCKS RELEASED ($1)"; exit "$2"; }
trap 'finish "신호로 끊김" 130' INT TERM
inner="LOCK_A=$GZ4_OUT/inner_a.lock LOCK_B=$GZ4_OUT/inner_b.lock"
say "4차 판정 칸 사슬(남은 기록 칸) $(git -C "$GZ4_ROOT" rev-parse --short HEAD)"
env $inner bash "$GZ4_ROOT/results/2026-12-10/lattice_gz4/run_gz.sh" "$GZ4_OUT"
say "4차 판정 칸 사슬 끝 rc $? ($(cat "$GZ4_OUT/STOPPED" 2>/dev/null || echo '멈춤 없음'))"
env $inner PART=ref bash "$GZ4_ROOT/results/2026-12-10/lattice_gz4/run_gz.sh" "$GZ4_OUT"
say "4차 참고 칸 사슬 끝 rc $? ($(cat "$GZ4_OUT/STOPPED_ref" 2>/dev/null || echo '멈춤 없음'))"
finish "모두 끝" 0
