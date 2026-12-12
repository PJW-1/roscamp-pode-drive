#!/usr/bin/env bash
# kept 줄이 하나라도 있는 로그만 골라 scan_kept.py로 사건 표를 만든다(읽기만, bag 읽기는 nice 19 · ionice idle).
# 쓰는 법(WSL): bash run_scan.sh [count_logs.sh 출력, 기본 /tmp/oldroute_counts.csv] [출력 CSV, 기본 /tmp/oldroute_events.csv]
# 접촉 판정은 창 2의 cleaner_judge.py를 쓴다: JUDGE_DIR로 그 폴더를 준다(기본은 12-12 집 PC의 위치).
set -eo pipefail
counts=${1:-/tmp/oldroute_counts.csv}
out=${2:-/tmp/oldroute_events.csv}
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
judge=${JUDGE_DIR:-/mnt/c/Users/pjw/ros2camp/wt/relkit-1214/results/2026-12-12/release_demo_1214/scripts}
set +u
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=$repo/pc/fleet_core:$PYTHONPATH
[ -r "$counts" ] || { echo "counts file not found: $counts" >&2; exit 2; }
# 열은 머리줄 이름으로 찾는다: count_logs.sh 출력(dir, log, ..., kept)도, 맨 앞에 set 열이 있고
# 폴더 열이 run_dir인 run_counts.csv도 받는다. 폴더가 /로 시작하지 않으면 ~/gz_runs 아래로 본다
head1=$(head -1 "$counts" | tr -d '\r')
case ",$head1," in
  *,kept,*) ;;
  *) echo "no kept column in $counts: $head1" >&2; exit 2 ;;
esac
case ",$head1," in
  *,dir,* | *,run_dir,*) ;;
  *) echo "no dir or run_dir column in $counts: $head1" >&2; exit 2 ;;
esac
mapfile -t logs < <(tr -d '\r' <"$counts" | awk -F, -v root="$HOME/gz_runs" '
  NR == 1 { for (i = 1; i <= NF; i++) col[$i] = i; dc = ("dir" in col) ? col["dir"] : col["run_dir"]; next }
  $col["kept"] > 0 { d = $dc; sub(/^\.\//, "", d); if (d !~ /^\//) d = root "/" d; print d "/" $col["log"] }')
echo "logs: ${#logs[@]}"
[ "${#logs[@]}" -gt 0 ] || { echo "no log with kept lines in $counts" >&2; exit 2; }
cd "$here"
# grep이 거를 줄만 남으면 1을 내므로 grep만 || true로 감싸고, scan_kept.py의 실패는 pipefail로 그대로 낸다
nice -n 19 ionice -c3 python3 scan_kept.py --out "$out" --judge-dir "$judge" "${logs[@]}" 2>&1 \
  | { grep -v "fleet map arena_v7" || true; }
