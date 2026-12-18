#!/usr/bin/env bash
# Git Bash에서: WSL 부하 평균 < 3 · 시험 프로세스 0 · Windows replay_fixes.py 0이 60 s 간격 두 번 이어지면 끝난다(최대 90분)
G=$(cd "$(dirname "$0")" && pwd); ok=0
for i in $(seq 90); do
  read -r load n < <(MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/ros2camp/wt/mppi-stuck-1218/results/2026-12-18/mppi_stuck/gz/quiet.sh 2>/dev/null)
  win=$(powershell.exe -NoProfile -Command "@(Get-CimInstance Win32_Process -Filter \"Name='python.exe'\" | Where-Object { \$_.CommandLine -match 'replay_fixes' }).Count" | tr -d '\r')
  if awk -v l="$load" 'BEGIN{exit !(l < 3)}' && [ "$n" = 0 ] && [ "$win" = 0 ]; then ok=$((ok + 1)); else ok=0; fi
  echo "$(date +%T) load $load others $n replay $win ok $ok"
  [ $ok -ge 2 ] && { echo "quiet $(date +%T)"; exit 0; }
  sleep 60
done
echo "still busy after 90 min $(date +%T)"; exit 1
