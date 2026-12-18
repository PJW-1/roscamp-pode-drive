#!/usr/bin/env bash
# 세 대 카메라 받기 · 보내기를 한 터미널에서. Ctrl+C로 모두 끈다. 기록은 runs/cam_*.log
D=$(dirname "$(readlink -f "$0")"); mkdir -p "$D/runs"; pids=()
for n in pode1 pode2 pode3; do for w in rx tx; do "$D/camera.sh" $w $n > "$D/runs/cam_${w}_$n.log" 2>&1 & pids+=($!); done; done
end() { trap - INT TERM HUP EXIT; kill -INT "${pids[@]}" 2> /dev/null; kill -TERM "${pids[@]}" 2> /dev/null; for n in pode1 pode2 pode3; do "$D/camera.sh" off $n; done; wait; echo "카메라 모두 끔"; }
trap end EXIT; trap 'exit 130' INT TERM HUP
echo "카메라 여섯 개 켬 $(date +%T)"; while sleep 5; do for p in "${pids[@]}"; do kill -0 "$p" 2> /dev/null || echo "$(date +%T) 죽은 프로세스 $p (runs/cam_*.log를 본다)"; done; done
