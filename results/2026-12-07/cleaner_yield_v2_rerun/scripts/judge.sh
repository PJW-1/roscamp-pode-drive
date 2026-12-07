#!/usr/bin/env bash
# G9b 재판정: 1단계 judge_s1.sh와 같은 명령(버리지 않은 판 모두 → yield_metrics.py --json → g9b_judge.py --test stage1), 네이티브 경로
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
WT=$(cd "$HERE/../../../.." && pwd)
T=$WT/results/2026-12-06/cleaner_yield_gz/scripts
R=/home/ane/gz_runs/a1207pm/g9b
O=${1:-$HERE/../runs}
source /opt/ros/jazzy/setup.bash
source /home/ane/ros2camp/academy_1207_pm/simenv.sh 76 || exit 2
source /home/ane/ros2camp/academy_1207_pm/ws_g9b/install/setup.bash
mkdir -p "$O"
ls "$R" > "$O/runs_ls.txt"
runs=$(ls -d $R/fleet8_baseline_[0-9] $R/fleet8_stage1_[0-9] $R/p3park_baseline_[0-9] $R/p3park_stage1_[0-9] 2>/dev/null)
echo "runs: $(echo $runs | wc -w)"
for r in $runs; do python3 "$T/yield_metrics.py" --check "$r" > /dev/null 2>&1; echo "$(basename "$r") check rc=$?"; done
python3 "$T/yield_metrics.py" $runs --json "$O/rerun.jsonl" --summary "$O/rerun_summary.md" --csv "$O/rerun.csv" \
  > "$O/metrics.out" 2>&1; echo "metrics rc=$?"
python3 "$T/g9b_judge.py" "$O/rerun.jsonl" --test stage1 > "$O/judge.txt" 2>&1; echo "judge rc=$?"
cat "$O/judge.txt"
