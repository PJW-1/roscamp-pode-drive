#!/bin/bash
# 사용자 요청(12-12 11:3x): 회전 안전 3회차 cartq_new 문제를 Gazebo 창 + rviz(pode3 Nav2 화면)로 다시 보기.
# 3회차와 같은 빌드(new1211 = 8ea8c7d27), 같은 관제 · pode_fsm 덮어쓰기(그때는 clean_swept_skip_after가 없었다).
S=/mnt/c/Users/pjw/ros2camp/wt/rotsafe-1210/results/2026-12-10/rotate_safe_gz/scripts
export RUNS_DIR=$HOME/gz_runs/rs1211_view RS_PLACED=first_model DOMAIN=74
export BUILD_DIR=$HOME/gg_build/rs1210/new1211/src/install CODE=8ea8c7d277df5510fd5fbc03e9b8e048de4aac83
export FLEET_PARAM_OVERRIDES="clean_box_skip=true clean_box_nav=true clean_box_retry=true clean_box_stuck_max=3 clean_box_nav_quit=true"
export GZ_LAUNCH_EXTRA="cleaner_ahead_stop:=true cleaner_ahead_footprint:=true gui:=true rviz:=pode3"
export PODE_FSM_OVERRIDES="rotate_guard=true ahead_all_legs=true rotate_guard_swept=true rotate_guard_fix_memory=true"
mkdir -p "$RUNS_DIR"
exec bash "$S/run_cell.sh" cartq new 1
