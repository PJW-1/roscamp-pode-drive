#!/usr/bin/env bash
# G9b 0단계 판 사슬(ABBA). 판 사이에 멈춤 표시 파일이 있으면 다음 판을 시작하지 않고 끝낸다
SP=/mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad
S=/mnt/c/Users/pjw/ros2camp/wt/w6-yieldgz/results/2026-12-06/cleaner_yield_gz/scripts
LOG=$SP/g9b_stage0_chain.log
export BUILD_DIR=$HOME/gg_build/w6-yieldgz DOMAIN=85 CODE_SHA=645f171c
plan="fleet8:baseline:1 fleet8:stage0:1 fleet8:stage0:2 fleet8:baseline:2 fleet8:baseline:3 fleet8:stage0:3 fleet8:stage0:4 fleet8:baseline:4 fleet8:baseline:5 fleet8:stage0:5 p3park:baseline:1 p3park:stage0:1 p3park:stage0:2 p3park:baseline:2 p3park:baseline:3 p3park:stage0:3"
for item in $plan; do
  if [ -e "$SP/g9b_pause" ]; then echo "$(date +%T) pause file, stop before $item" >> "$LOG"; exit 10; fi
  IFS=: read -r scene cell k <<< "$item"
  if [ -d "$HOME/gz_runs/cleaner_yield_gz/${scene}_${cell}_$k" ]; then echo "$(date +%T) skip $item (folder exists)" >> "$LOG"; continue; fi
  echo "$(date +%T) start $item" >> "$LOG"
  bash "$S/run_yield.sh" "$scene" "$cell" 1 "$k" >> "$SP/g9b_stage0_runs.out" 2>&1
  rc=$?
  echo "$(date +%T) end $item rc=$rc" >> "$LOG"
  [ $rc = 0 ] || { echo "$(date +%T) stop chain rc=$rc" >> "$LOG"; exit $rc; }
done
echo "$(date +%T) chain done" >> "$LOG"
