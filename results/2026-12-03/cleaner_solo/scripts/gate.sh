# 관제를 띄우기 전 관문: /central/orders 발행자가 하나(판 스위치)이고 run_mode가 STOP인가 (source로 읽는다)
# 지금 셸의 ROS 설정으로 묻는다. 디스커버리 서버를 쓰면 SUPER 클라이언트여야 그래프가 보인다
board_is_stop() {
  local n mode
  n=$(timeout 20 ros2 topic info /central/orders 2> /dev/null | awk '/^Publisher count:/ {print $3}')
  [ "$n" = 1 ] || { echo "/central/orders 발행자 ${n:-?}개(1개여야 한다). 남은 판 스위치를 내린다"; return 1; }
  mode=$(timeout 15 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
    --field run_mode /central/orders fleet_interfaces/msg/OrderBoard 2> /dev/null | head -1)
  [ "$mode" = STOP ] || { echo "run_mode ${mode:-?}(STOP이어야 한다). 판 스위치에 s"; return 1; }
  # 읽는 사이에 발행자가 늘지 않았나
  n=$(timeout 20 ros2 topic info /central/orders 2> /dev/null | awk '/^Publisher count:/ {print $3}')
  [ "$n" = 1 ] || { echo "/central/orders 발행자가 ${n:-?}개로 바뀌었다"; return 1; }
}
