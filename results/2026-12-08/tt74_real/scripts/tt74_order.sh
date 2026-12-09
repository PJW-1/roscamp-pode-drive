#!/usr/bin/env bash
# TT-74 실물 R2 `order` 판, 스택 하나(pode2). 로봇을 P-1 (0.12, 0.10)에 북쪽으로 놓은 뒤 PC에서:
#   STACK=A1 TAG=1209_A1 SSH_MUX=1 OVER_SLOW_STOP=1 DOCK_STUB=1 bash tt74_order.sh
# 기준: docs/tt74_real_criteria_2026-12-07.md 2.2 · 2.4절, 7절 P5.
# 스택 A1 · A2 = 후보 (가)(MPPI_G_SETTLE=1 MPPI_G_REGEN=0), B1 · B2 = 후보 (나)(MPPI_G_SETTLE=1 MPPI_G_REGEN=1).
# 주문 네 건(controller마다 2건, ABBA): A1 · B2는 RPP G G RPP, B1 · A2는 G RPP RPP G.
#   스택 넷이면 후보마다 4건 · RPP 8건(6.2절 최소). 주문마다 order_g.sh(CTL=RPP|G)를 부른다:
#   order_g.sh가 그 스택 값으로 띄우고 2.2절 파라미터 셋을 확인한 뒤 주문 R-001 한 건을 돌린다.
#   로봇이 P-1에 서면 Ctrl+C로 그 주문을 끝낸다(order_g.sh가 PAUSE · 내리기 · 가져오기를 한다). 이 스크립트는
#   Ctrl+C에 끝나지 않고 운영자에게 결과(SHIPPED · P-1, 주문판 빔, 메모)를 물은 뒤 다음 주문으로 간다.
# 안전: 주문마다 ORDER_GUARD_S=900(로봇 쪽 주문 시간 제한: SSH가 끊겨도 900 s 뒤 로봇이 스스로 Nav2 PAUSE · stop.sh)과
#   LINK_WATCH=1(PC가 1 s마다 ping, 3번 잇달아 안 되면 바퀴를 손으로 멈추라고 찍고 판을 멈춤)로 order_g.sh를 부른다.
# 주의: 주문마다 스택을 새로 띄운다(controller_server 프로세스가 주문마다 하나). 같은 스택 이름의 네 주문은 같은 값이다.
# 멈춤: order_g.sh가 쓰로틀 · 50 ms 초과 · 감시 실패 · 시작 확인 실패로 멈추면(판 기록 "멈춤:") 다음 주문을 돌지 않는다.
#   G 주문 뒤에는 그 주문의 launch 로그(../robot/launch_<주문 TAG>.log) 정착 요약 줄을 읽어 timeouts가 settles의
#   절반을 넘으면(5절) 멈춘다. 줄을 읽지 못해도 모르므로 멈춘다(마지막 주문 뒤에도 멈춤으로 끝나 남은 스택을 띄우지 않게).
# 남은 주문부터: FROM_ORDER=<2 ~ 4>(기본 1). ABBA 순서표의 그 번호부터 돌고 주문 TAG는 원래 번호를 쓴다.
#   앞 판을 그만둔 뒤 TAG=<앞 TAG>_r FROM_ORDER=<남은 첫 번호>로 부른다(그만둘 때 판 기록에 찍는다).
# 다르게: DRY=1(명령만 출력) RVIZ=0 WS=<PC 관제 작업공간> NS=pode2
# 결과: ../robot/<TAG>_o1_<CTL> ~ <TAG>_o4_<CTL>, ../runs/orders_<TAG>.csv · notes_<TAG>.csv · run_<TAG>_o*.log
set -uo pipefail
STACK=${STACK:-}
TAG=${TAG:-1209_${STACK}}
DRY=${DRY:-0}
FROM_ORDER=${FROM_ORDER-1}
SSH_MUX=${SSH_MUX-1}
OVER_SLOW_STOP=${OVER_SLOW_STOP-1}
DOCK_STUB=${DOCK_STUB-1}
ORDER_GUARD_S=900     # 로봇 쪽 주문 시간 제한(s). 12-03 주문 한 건은 수 분이라 넉넉히
here=$(dirname "$(readlink -f "$0")")
plan=$(dirname "$here")
runs="$plan/runs"
orders="$runs/orders_$TAG.csv"
notes="$runs/notes_$TAG.csv"

case $STACK in
  A1|B2) SEQ=(RPP G G RPP) ;;
  B1|A2) SEQ=(G RPP RPP G) ;;
  *) echo "bad STACK: use A1, B1, B2 or A2"; exit 2 ;;
esac
case $STACK in A*) REGEN=0 ;; B*) REGEN=1 ;; esac
[[ $DRY == 0 || $DRY == 1 ]] || { echo "bad DRY: $DRY"; exit 2; }
[[ $SSH_MUX == 0 || $SSH_MUX == 1 ]] || { echo "bad SSH_MUX: $SSH_MUX"; exit 2; }
[[ $OVER_SLOW_STOP == 0 || $OVER_SLOW_STOP == 1 ]] || { echo "bad OVER_SLOW_STOP: $OVER_SLOW_STOP"; exit 2; }
[[ $DOCK_STUB == 1 ]] || { echo "DOCK_STUB=1 only (2.4절: 관제 + 가짜 팔, 도킹 대역)"; exit 2; }
[[ $TAG =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
[[ $FROM_ORDER =~ ^[1-4]$ ]] || { echo "bad FROM_ORDER: $FROM_ORDER (1 ~ 4)"; exit 2; }
dry() { [ "$DRY" = 1 ]; }
say() { if dry; then echo "$*"; else echo "$(date +%T) $*" | tee -a "$runs/run_$TAG.log"; fi; }
ask() {
  local reply=
  if dry; then echo "[운영자] $1"; REPLY=; return 0; fi
  printf '%s ' "$1" >&2
  IFS= read -r -u 3 reply || reply=
  REPLY=$reply
}
yes_no() {  # 묻는 말 -> y/n만 받는다
  while :; do
    ask "$1 (y/n):"
    dry && { REPLY=y; return 0; }
    case $REPLY in y|n) return 0 ;; esac
  done
}

if ! dry; then
  exec 3< "${TT74_INPUT:-/dev/tty}" || { echo "운영자 입력(${TT74_INPUT:-/dev/tty})을 열지 못했다"; exit 2; }
  mkdir -p "$runs"
  [ ! -e "$orders" ] || { echo "$orders가 이미 있다. TAG를 바꾼다"; exit 2; }
  echo "pc_time,tag,stack,order,controller,order_tag,rc,stopped,shipped_at_p1,board_empty" > "$orders"
  [ -e "$notes" ] || echo "pc_time,tag,stack,order,legs,code,text" > "$notes"
fi
# G 주문의 정착 시간 초과(5절): 그 주문 launch 로그의 마지막 정착 요약 줄. 넘거나 모르면 멈춘다(마지막 주문 뒤에도)
settle_check() {  # 주문번호 주문TAG
  local f="$plan/robot/launch_$2.log" line s t
  if dry; then echo "[pc] 정착 확인: $f의 delay_comp_settle FollowPathMPPI_G 줄(timeouts > settles/2면 멈춤)"; return 0; fi
  line=$(grep -a "delay_comp_settle FollowPathMPPI_G:" "$f" 2> /dev/null | tail -1)
  s=$(sed -n 's/.* settles=\([0-9][0-9]*\).*/\1/p' <<<"$line")
  t=$(sed -n 's/.* timeouts=\([0-9][0-9]*\).*/\1/p' <<<"$line")
  if [ -z "$s" ] || [ -z "$t" ]; then
    say "멈춤: 주문 $1의 정착 요약 줄을 읽지 못했다($f). 정착 시간 초과를 모르므로 남은 주문 · 남은 스택을 띄우지 않는다"; exit 1
  fi
  say "주문 $1 정착: settles=$s timeouts=$t"
  if [ $((2 * t)) -gt "$s" ]; then
    say "멈춤: 주문 $1 정착 시간 초과 timeouts=$t > settles=$s의 절반(5절). 남은 주문 · 남은 스택을 돌지 않는다(두 후보 판정 못 함 6.5)"; exit 1
  fi
}
# 남은 주문 TAG: tt74_judge_all.sh가 읽는 꼴(<스택>, <스택>_r, <스택>_r2)만 안내한다. _r2 뒤는 사용자에게 묻는다
if [[ $TAG =~ _r$ ]]; then RTAG=${TAG%_r}_r2
elif [[ $TAG =~ _r[0-9]+$ ]]; then RTAG=
else RTAG=${TAG}_r; fi
rest_tag() {  # 조사(은/을) -> 남은 주문 TAG 안내
  if [ -n "$RTAG" ]; then echo "남은 주문$1 TAG=${RTAG}로"
  else echo "남은 주문 TAG는 판정기 이름 규칙(_r · _r2)을 넘는다. 사용자에게 묻는다"; fi
}
say "== $TAG 시작: R2 스택 $STACK(MPPI_G_SETTLE=1 MPPI_G_REGEN=$REGEN), 주문 ${SEQ[*]}, 주문 $FROM_ORDER부터 (DRY=$DRY)"
interrupted=0
trap 'interrupted=1' INT
for k in "${!SEQ[@]}"; do
  [ $((k + 1)) -ge "$FROM_ORDER" ] || continue
  ctl=${SEQ[$k]}
  otag="${TAG}_o$((k + 1))_$ctl"
  # Ctrl+C는 위에서 삼키므로 판 전체를 그만둘 자리를 다음 주문 앞에 둔다(이 판의 첫 주문 앞 · 마지막 주문 뒤에는 묻지 않는다)
  if [ $((k + 1)) -gt "$FROM_ORDER" ]; then
    yes_no "주문 $((k + 1))($ctl)을 시작할까(n이면 판을 멈춘다)"
    [ "$REPLY" = y ] || { say "멈춤: 운영자가 주문 $((k + 1)) 앞에서 그만뒀다. $(rest_tag 은)(FROM_ORDER=$((k + 1)))"; exit 1; }
  fi
  say "== 주문 $((k + 1)): controller $ctl, TAG $otag. 로봇이 P-1에 서면 Ctrl+C"
  CTL=$ctl TAG=$otag MPPI_G_SETTLE=1 MPPI_G_REGEN=$REGEN SSH_MUX=$SSH_MUX OVER_SLOW_STOP=$OVER_SLOW_STOP \
    ORDER_GUARD_S=$ORDER_GUARD_S LINK_WATCH=1 \
    DRY=$DRY bash "$here/order_g.sh" "$@" 3<&-
  rc=$?
  interrupted=0
  stopped=0
  if dry; then [ $rc = 0 ] || { say "멈춤: order_g.sh DRY가 $rc로 끝났다"; exit 1; }
  else grep -q "멈춤:" "$runs/run_$otag.log" 2> /dev/null && stopped=1
    [ $rc = 0 ] || [ $rc = 130 ] || stopped=1
  fi
  yes_no "주문 $((k + 1))($ctl): 주문이 SHIPPED이고 로봇이 P-1에 섰나"; shipped=$REPLY
  yes_no "주문 $((k + 1)) 뒤 central 주문판이 비었나"; board=$REPLY
  dry || echo "$(date +%T),$TAG,$STACK,$((k + 1)),$ctl,$otag,$rc,$stopped,$shipped,$board" >> "$orders"
  while :; do
    ask "주문 $((k + 1))($ctl) 메모. '코드 설명' 한 줄씩(S2 접촉 · S4 개입 · D4 외부 원인 · N 기타), 빈 줄이면 끝:"
    [ -n "$REPLY" ] || break
    code=${REPLY%% *}; text=${REPLY#"$code"}; text=${text# }
    case $code in S2|S4|D4|N) ;; *) say "모르는 코드 $code(S2 · S4 · D4 · N만)"; continue ;; esac
    echo "$(date +%T),$TAG,$STACK,$((k + 1)),$otag,$code,${text//,/;}" >> "$notes"
    say "메모 주문 $((k + 1)): $code $text"
  done
  say "주문 $((k + 1)) 끝: 종료 코드 $rc, 멈춤 $stopped, SHIPPED·P-1 $shipped, 주문판 빔 $board"
  if [ $stopped = 1 ]; then say "멈춤: 주문 $((k + 1))에서 판이 멈췄다(run_$otag.log). 남은 주문을 돌지 않는다"; exit 1; fi
  [ "$ctl" = G ] && settle_check $((k + 1)) "$otag"
  if [ "$board" != y ]; then
    rest=; [ $((k + 2)) -le ${#SEQ[@]} ] && rest="(FROM_ORDER=$((k + 2)))"
    say "멈춤: central 주문판이 비지 않았다. 정리한 뒤 $(rest_tag 을)$rest"; exit 1
  fi
done
say "$TAG 끝: 주문 $((${#SEQ[@]} - FROM_ORDER + 1))건"
exit 0
