#!/usr/bin/env bash
# 판 도중 감시(run_gap4.sh가 부름). 판이 끝나거나 메모리 멈춤이면 돌아온다.
#   메모리 안전장치: WATCH_INTERVAL(10 s)마다 MemAvailable(MB)과 gz sim RSS 합(MB). MEM_MIN_MB(1500) 밑이면 판을 멈춘다
#   GPU: 한 번 남긴다(gz sim이 G 프로세스로 보여야 한다)
#   칸 설정 값: FollowWall 목표 틈과 AMCL update_min_d를 읽힐 때까지 다시 읽는다.
#   읽기는 백그라운드 무리로 돌려, 막혀도 메모리 검사가 늦어지지 않는다
# 사용: watch_run.sh <판 pgid> <판 폴더> <시작 시각 s> <판 이름>
ROS2=${ROS2:-ros2}
NVIDIA_SMI=${NVIDIA_SMI:-nvidia-smi}
WATCH_INTERVAL=${WATCH_INTERVAL:-10}
MEM_MIN_MB=${MEM_MIN_MB:-1500}
PARAM_AFTER_S=${PARAM_AFTER_S:-60}
GPU_AFTER_S=${GPU_AFTER_S:-60}
MEMINFO=${MEMINFO:-/proc/meminfo}
STOP_WAIT_S=${STOP_WAIT_S:-30}

if [ "$1" = __params ]; then  # 백그라운드 읽기: 두 값을 읽어 한 번에 바꿔 쓴다
  out=$2
  # --foreground: timeout이 따로 무리를 만들지 않아, 판이 끝날 때 이 무리째 멈출 수 있다
  tg=$(timeout --foreground 20 "$ROS2" param get --no-daemon /pode3/controller_server FollowWall.target_gap 2>&1 | tr '\n' ' ')
  um=$(timeout --foreground 20 "$ROS2" param get --no-daemon /pode3/amcl update_min_d 2>&1 | tr '\n' ' ')
  printf 'target_gap %s\nupdate_min_d %s\n' "$tg" "$um" > "$out/params_live.tmp" && mv "$out/params_live.tmp" "$out/params_live.txt"
  exit 0
fi

lpid=$1; out=$2; t0=$3; name=$4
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

echo "# t_s mem_available_mb gz_rss_mb load1" > "$out/mem.txt"
gpu_done=0; param_done=0; reader=""
while alive "$lpid"; do
  el=$(( $(date +%s) - t0 ))
  # 끝난 읽기를 거두고, 못 읽었으면 다음 반복에 다시 띄운다
  if [ -n "$reader" ] && ! alive "$reader"; then
    wait "$reader" 2>/dev/null; reader=""
    params_ok && param_done=1
  fi
  if [ $param_done = 0 ] && [ -z "$reader" ] && [ $el -ge "$PARAM_AFTER_S" ]; then
    # 출력은 파일로만 남기고, 부른 쪽 파이프를 붙잡지 않는다
    setsid bash "$0" __params "$out" > /dev/null 2>&1 < /dev/null &
    reader=$!
  fi
  if [ $gpu_done = 0 ] && [ $el -ge "$GPU_AFTER_S" ]; then "$NVIDIA_SMI" pmon -c 1 > "$out/gpu.txt" 2>&1; gpu_done=1; fi
  avail=$(awk '/MemAvailable/ {print int($2/1024)}' "$MEMINFO")
  rss=$(ps -eo rss,args | awk '/gz sim/ && !/awk/ {s+=$1} END {print int(s/1024)}')
  echo "$el $avail $rss $(cut -d' ' -f1 /proc/loadavg)" >> "$out/mem.txt"
  # 값을 못 읽으면 남은 메모리를 모르는 것이니 멈춘다
  if [ -z "$avail" ] || [ "$avail" -lt "$MEM_MIN_MB" ]; then
    echo "[$name] MEMSTOP MemAvailable ${avail:-unknown} MB at ${el}s" | tee -a "$out/run_meta.txt"
    touch "$out/MEMSTOP"
    stop_group "$lpid"
    break
  fi
  sleep "$WATCH_INTERVAL"
done
# 판이 끝났는데 아직 도는 읽기는 무리째 멈춘다
if [ -n "$reader" ]; then
  kill -TERM -- "-$reader" 2>/dev/null
  wait "$reader" 2>/dev/null
  sleep 1
  kill -KILL -- "-$reader" 2>/dev/null
fi
exit 0
