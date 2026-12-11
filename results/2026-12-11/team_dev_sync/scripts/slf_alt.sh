#!/usr/bin/env bash
# shared_lane_failure를 바탕 main과 합친 트리에서 번갈아 3판씩(main, merged, main, merged, main, merged).
# 12-07 8.6과 같은 방식. 각 트리의 빌드(~/gg_build/s1211/<이름>/src/install)를 쓴다. fleet_manager 잠금 안에서 돈다.
OUT=$HOME/gg_build/s1211/slf_alt
rm -rf "${OUT:?}"; mkdir -p "$OUT"
ID='test/test_scenario_integration.py::test_scenario_finishes_and_matches_the_contract[shared_lane_failure]'
for i in 1 2 3; do
  for name in main merged; do
    (
      # shellcheck disable=SC1091
      source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh
      # shellcheck disable=SC1090
      source "$HOME/gg_build/s1211/$name/src/install/setup.bash"
      cd "$HOME/gg_build/s1211/$name/src/pc/fleet_manager" || exit 3
      flock "$HOME/.fleet_manager_tests.lock" timeout -k 30 1200 python3 -m pytest -q -p no:cacheprovider \
        -o junit_family=xunit2 "--junitxml=$OUT/${name}_$i.xml" "$ID"
    ) > "$OUT/${name}_$i.log" 2>&1
    rc=$?
    python3 /mnt/c/Users/pjw/ros2camp/wt/sync-1211/results/2026-12-11/team_dev_sync/scripts/fix_xml.py \
      "$OUT/${name}_$i.xml" "test/test_scenario_integration.py::test_scenario_finishes_and_matches_the_contract[shared_lane_failure]" "$rc"
    echo "$name run $i rc=$rc $(grep -E '(passed|failed|error)' "$OUT/${name}_$i.log" | tail -1)" | tee -a "$OUT/summary.txt"
  done
done
echo done >> "$OUT/summary.txt"
