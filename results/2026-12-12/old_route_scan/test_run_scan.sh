#!/usr/bin/env bash
# run_scan.sh가 실패를 성공(exit 0)으로 숨기지 않는지 본다. WSL에서: bash test_run_scan.sh
set -u
here=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
fail=0
expect_fail() {  # 이름, 명령...
  local name=$1
  shift
  if "$@" >"$tmp/out.txt" 2>&1; then
    echo "FAIL $name: exit 0"
    fail=1
  else
    echo "ok $name (exit $?)"
  fi
}
head='dir,log,keep_on_lines,kept,changed'
expect_fail missing_counts bash "$here/run_scan.sh" "$tmp/none.csv" "$tmp/o1.csv"
printf '%s\n' "$head" >"$tmp/empty.csv"
expect_fail no_logs bash "$here/run_scan.sh" "$tmp/empty.csv" "$tmp/o2.csv"
printf '%s\n./x,launch.log,1,1,0\n' "$head" >"$tmp/one.csv"
expect_fail python_fails env JUDGE_DIR="$tmp/no_judge" bash "$here/run_scan.sh" "$tmp/one.csv" "$tmp/o3.csv"
# run_counts.csv처럼 맨 앞에 set 열이 있고 폴더 열 이름이 run_dir이며 ./가 없어도 ~/gz_runs 아래 로그를 고른다
printf 'set,run_dir,log,keep_on_lines,kept,changed\nclean_tuck,zz_none/a,launch.log,1,1,0\n' >"$tmp/set.csv"
expect_fail set_column bash "$here/run_scan.sh" "$tmp/set.csv" "$tmp/o4.csv"
if grep -q "$HOME/gz_runs/zz_none/a/launch.log" "$tmp/out.txt"; then
  echo "ok set_column path"
else
  echo "FAIL set_column path: $(grep -m1 zz_none "$tmp/out.txt")"
  fail=1
fi
exit $fail
