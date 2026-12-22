#!/usr/bin/env bash
# 가짜 주문 한 판: fakerun.sh <새 TAG> <주문 창 id> [skip]. 로봇 → 구성 요소 13개 확인 → 위치 확인 · 관제 → 주문. 실패하면 거기서 멈춘다(로봇은 안 움직임)
source "$(dirname "$(readlink -f "$0")")/env.sh"; cd "$IT" || exit 1; T=${1:?TAG} P=${2:?주문 창}; H=${HERDR_BIN_PATH:-herdr}
if [ "${3:-}" != skip ]; then
  PARALLEL=1 ./robots.sh start "$T" > "runs/robots_$T.log" 2>&1 || { echo "로봇 시작 실패"; tail -5 "runs/robots_$T.log"; exit 1; }
  echo "로봇 시작 명령 끝 $(date +%T)"
fi
for h in 200 201 11; do ( for _ in $(seq 35); do
    n=$(ssh -o BatchMode=yes pinky@192.168.2.$h 'cd ~/nav2fleet_real; grep -c "Loaded node" "$(ls -t logs/launch_*.log | head -1)"'); [ "${n:-0}" -ge 13 ] && break; sleep 2; done; echo "$h $n" ) & done | tee runs/.loaded; wait
[ "$(awk '$2>=13' runs/.loaded | wc -l)" = 3 ] || { echo "구성 요소가 덜 올라온 로봇이 있다: 멈춤 $(date +%T)"; exit 1; }
echo "세 대 모두 올라옴 $(date +%T)"
pgrep -f pode_vision/camera_rx > /dev/null || "$H" pane run w2:p3V "./cameras.sh" > /dev/null  # 카메라는 로봇이 다 올라온 뒤에
sleep 8; [ "$(pgrep -fc 'lib/pode_vision/camera_rx')" -ge 3 ] || { echo "카메라 받기가 셋보다 적다: 멈춤"; exit 1; }
FAKE_ORDER=1 OUT_SIDE=1 ./again.sh "$T" || { echo "관제 준비 실패"; exit 1; }
"$H" pane run "$P" "OUT_SIDE=1 ./orders.sh" > /dev/null; echo "주문 시작 명령 $(date +%T)"
