#!/bin/bash
# 12-05 재판 19판(V5 · V8b · V1 · V2 · V3 · V7 · V6)을 12-05 판정 도구(459064ea와 같은 사본)와 12-06 판정 도구로
# 원자료에서 다시 판정한다. 원자료(WSL ~/gz_runs/cleaner_v2_gz_rerun/)는 읽기만 하고, 출력은 이 폴더에만 쓴다.
#   MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/w6-tt75fix/results/2026-12-06/cleaner_static_v3_gz/recheck/rejudge_v3tool.sh
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
# bag 메시지 형식(관제 · FollowWall 인터페이스)만 12-05 재판 빌드에서 읽는다(읽기만, 그 빌드에 쓰지 않음).
# fleet_core는 이 worktree 것을 앞에 둔다
source ~/gg_build/w5_tt75gz/install/setup.bash
W=/mnt/c/Users/pjw/ros2camp/wt/w6-tt75fix
export PYTHONPATH=$W/pc/fleet_core:$PYTHONPATH
R=$HOME/gz_runs/cleaner_v2_gz_rerun
OUT=$W/results/2026-12-06/cleaner_static_v3_gz/recheck
runs=()
for n in v5_1 v5_2 v5_3 v8b_1 v8b_2 v1_1 v1_2 v1_3 v2_1 v2_2 v3_1 v3_2 v3_3 v7_1 v7_2 v7_3 v6_1 v6_2 v6_3; do
  runs+=("$R/$n")
done
OLD=$W/results/2026-12-05/cleaner_static_v2_gz_rerun/scripts/analyze.py
NEW=$W/results/2026-12-06/cleaner_static_v3_gz/scripts/analyze.py
nice -n 10 python3 "$OLD" "${runs[@]}" --json "$OUT/analysis_old_tool.jsonl" > "$OUT/judge_old_tool.txt" 2> "$OUT/judge_old_tool.err"
echo "old rc=$?"
nice -n 10 python3 "$NEW" "${runs[@]}" --json "$OUT/analysis_new_tool.jsonl" > "$OUT/judge_new_tool.txt" 2> "$OUT/judge_new_tool.err"
echo "new rc=$?"
paste -d'|' "$OUT/judge_old_tool.txt" "$OUT/judge_new_tool.txt"
