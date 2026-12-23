#!/usr/bin/env bash
# 10 cm 후진 + 위치 확인 6판(README.md 1절): 지난 후진 6판과 같은 도구(가지 exp/plan-backup-2026-12-23의 worktree)를 고치지 않고 부른다.
# 다른 것은 빌드(~/gg_build/tight)뿐이고, 그 원본 yaml의 plan_fail_backup_m만 0.10으로 켠다(끝나면 0으로 되돌린다). six.sh [판 이름 ...]
export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/backcmp2} SRC=$HOME/gg_build/tight/src AGENT_ENV_DIR=${AGENT_ENV_DIR:-$HOME/.config/pode_agent}
TOOLS=/mnt/c/Users/pjw/ros2camp/wt/plan-backup/results; P=$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml
[ $# -gt 0 ] || set -- RA1 RB1 RA2 RB2 RA3 RB3
trap 'sed -i "s/^plan_fail_backup_m: 0.10 /plan_fail_backup_m: 0 /" "$P"' EXIT
sed -i 's/^plan_fail_backup_m: 0 /plan_fail_backup_m: 0.10 /' "$P"; grep -q '^plan_fail_backup_m: 0.10 ' "$P" && grep -q '^agent_pose_fit: 0.18 ' "$P" || { echo "the switches are not set"; exit 2; }
bash "$TOOLS/2026-12-23/agent_arm/turns.sh" "$@"
