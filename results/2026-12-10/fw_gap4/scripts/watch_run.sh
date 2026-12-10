#!/usr/bin/env bash
# 판 도중 감시(run_gap4.sh가 run_lib.sh의 guard_run으로 부름). 판이 끝나거나 메모리 멈춤이면 0으로 돌아온다.
#   메모리 안전장치: <간격 s>마다 맨 먼저 MemAvailable(MB)을 읽어 남기고, <하한 MB> 밑이면 판을 멈춘다.
#     다음 검사는 마감 시각(앞 검사 + 간격)에 한다. 다른 기록은 이 검사를 막지 않는다
#   GPU 한 번, 칸 설정 값(FollowWall 목표 틈, AMCL update_min_d) 읽기: 둘 다 백그라운드 무리로 돌린다
#   이 스크립트가 신호로 끝나면 백그라운드 무리를 치우고 0이 아닌 코드로 끝난다(guard_run이 판을 멈춘다)
# 사용: watch_run.sh <판 pgid> <판 폴더> <시작 시각 s> <판 이름> <간격 s> <메모리 하한 MB>
#   간격 · 하한은 run_gap4.sh가 criteria_gap4.json에서 읽어 넘긴다.
#   아래 환경 변수는 시험용 대체 입력이다(run_gap4.sh는 이것이 있으면 판을 시작하지 않는다)
ROS2=${ROS2:-ros2}
NVIDIA_SMI=${NVIDIA_SMI:-nvidia-smi}
PARAM_AFTER_S=${PARAM_AFTER_S:-60}
GPU_AFTER_S=${GPU_AFTER_S:-60}
MEMINFO=${MEMINFO:-/proc/meminfo}
STOP_WAIT_S=${STOP_WAIT_S:-30}

if [ "$1" = __params ]; then  # 백그라운드 읽기: 두 값을 읽어 한 번에 바꿔 쓴다
  out=$2
  # --foreground: timeout이 따로 무리를 만들지 않아, 이 무리째 멈출 수 있다
  tg=$(timeout --foreground 20 "$ROS2" param get --no-daemon /pode3/controller_server FollowWall.target_gap 2>&1 | tr '\n' ' ')
  um=$(timeout --foreground 20 "$ROS2" param get --no-daemon /pode3/amcl update_min_d 2>&1 | tr '\n' ' ')
  printf 'target_gap %s\nupdate_min_d %s\n' "$tg" "$um" > "$out/params_live.tmp" && mv "$out/params_live.tmp" "$out/params_live.txt"
  exit 0
fi
if [ "$1" = __gpu ]; then  # 백그라운드 GPU 기록(한 번)
  timeout --foreground 10 "$NVIDIA_SMI" pmon -c 1 > "$2/gpu.txt" 2>&1
  exit 0
fi

lpid=$1; out=$2; t0=$3; name=$4; interval=$5; mem_min=$6
case "$interval" in ''|*[!0-9]*) echo "watch_run: bad interval '$interval'"; exit 2 ;; esac
case "$mem_min" in ''|*[!0-9]*) echo "watch_run: bad memory threshold '$mem_min'"; exit 2 ;; esac
[ "$interval" -gt 0 ] && [ "$mem_min" -gt 0 ] || { echo "watch_run: interval and threshold must be > 0"; exit 2; }

# 좀비는 끝난 것으로 본다(판은 이 스크립트의 자식이 아니라, 부모가 거둘 때까지 좀비로 남을 수 있다)
alive() { local st; st=$(ps -o stat= -p "$1" 2>/dev/null) || return 1; case $st in Z*) return 1 ;; esac; }
group_alive() { ps -o stat= -g "$1" 2>/dev/null | grep -q '^[^Z]'; }
stop_group() {  # $1 = pgid
  [ -n "$1" ] || return 0
  kill -INT -- "-$1" 2>/dev/null
  for i in $(seq 1 "$STOP_WAIT_S"); do group_alive "$1" || return 0; sleep 1; done
  kill -TERM -- "-$1" 2>/dev/null; sleep 5
  kill -KILL -- "-$1" 2>/dev/null
}
params_ok() {
  grep -q '^target_gap .*Double value is' "$out/params_live.txt" 2>/dev/null \
    && grep -q '^update_min_d .*Double value is' "$out/params_live.txt" 2>/dev/null
}
reader=""; gpu=""; nap=""
cleanup() {  # 백그라운드 무리(읽기, GPU)와 남은 sleep을 치운다
  local g
  [ -z "$nap" ] || kill "$nap" 2>/dev/null
  for g in $reader $gpu; do kill -TERM -- "-$g" 2>/dev/null; done
  sleep 0.5
  for g in $reader $gpu; do kill -KILL -- "-$g" 2>/dev/null; done
}
trap cleanup EXIT
trap 'exit 143' TERM
trap 'exit 130' INT

echo "# t_s mem_available_mb gz_rss_mb load1 | interval_s $interval mem_min_mb $mem_min" > "$out/mem.txt"
gpu_done=0; param_done=0
next=$(date +%s)
while alive "$lpid"; do
  # 1) 메모리 안전장치: 맨 먼저, 다른 일보다 앞서
  el=$(( $(date +%s) - t0 ))
  avail=$(awk '/MemAvailable/ {print int($2/1024)}' "$MEMINFO")
  # 값을 못 읽으면 남은 메모리를 모르는 것이니 멈춘다
  if [ -z "$avail" ] || [ "$avail" -lt "$mem_min" ]; then
    echo "$el ${avail:-unknown} - -" >> "$out/mem.txt"
    echo "[$name] MEMSTOP MemAvailable ${avail:-unknown} MB at ${el}s (threshold $mem_min MB)" | tee -a "$out/run_meta.txt"
    touch "$out/MEMSTOP"
    stop_group "$lpid"
    break
  fi
  rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
  echo "$el $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
  # 2) 끝난 백그라운드 일을 거두고, 필요하면 새로 띄운다(기다리지 않음)
  if [ -n "$reader" ] && ! alive "$reader"; then
    wait "$reader" 2>/dev/null; reader=""
    params_ok && param_done=1
  fi
  if [ -n "$gpu" ] && ! alive "$gpu"; then wait "$gpu" 2>/dev/null; gpu=""; fi
  if [ $param_done = 0 ] && [ -z "$reader" ] && [ $el -ge "$PARAM_AFTER_S" ]; then
    setsid bash "$0" __params "$out" > /dev/null 2>&1 < /dev/null &
    reader=$!
  fi
  if [ $gpu_done = 0 ] && [ $el -ge "$GPU_AFTER_S" ]; then
    setsid bash "$0" __gpu "$out" > /dev/null 2>&1 < /dev/null &
    gpu=$!; gpu_done=1
  fi
  # 3) 다음 마감 시각까지 잔다(신호를 바로 받도록 백그라운드 sleep + wait)
  next=$(( next + interval ))
  d=$(( next - $(date +%s) ))
  [ $d -gt 0 ] || { d=0; next=$(date +%s); }
  sleep "$d" &
  nap=$!; wait "$nap"; nap=""
done
exit 0
