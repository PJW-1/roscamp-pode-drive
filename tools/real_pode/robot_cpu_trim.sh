#!/usr/bin/env bash
# 로봇 CPU 줄이기 후보 둘(exp/cpu-trim-2026-12-04 results/2026-12-04/cpu_trim/README.md 6절):
#   jupyter-notebook 서비스(부팅 직후 15 %, 뒤에 4 ~ 5 %), 데스크톱(gdm 로그인 화면 · gnome-shell, 약 7 ~ 12 %)
# PC에서 친다:
#   robot_cpu_trim.sh ROBOT_HOST          보여 주기만(기본). 지금 상태와 apply · revert가 칠 명령을 보인다. 로봇을 바꾸지 않는다
#   robot_cpu_trim.sh ROBOT_HOST apply    끈다(사용자 결정 뒤에만). 바꾸기 전 상태를 로봇 ~/nav2fleet_real/logs/cpu_trim_before.txt에 남긴다
#   robot_cpu_trim.sh ROBOT_HOST revert   그 파일대로 되돌린다. 파일이 없으면 거절한다(끝 코드 1).
#                                         REVERT_ASSUME_1204=1이면 12-04에 본 상태(graphical.target, jupyter 켬 · 돎, 로그인 화면 켬)로 되돌린다
# apply · revert는 로봇에서 스택(start.sh)이 돌면 거절한다. 스택 검사와 변경은 한 원격 셸 안에서 차례로 하고,
# start.sh가 쓰는 시작 잠금(logs/start.lock)을 flock -n으로 잡은 채 바꾼다(그동안 start.sh는 시작하지 못한다).
# 스택이 돈다 · 검사 오류(ssh 255, pgrep 오류) · 상태를 읽지 못함 · 상태 값이 예상 밖 · sudo가 비밀번호를 물음이면
# 아무것도 바꾸지 않고 끝낸다. 예상 값: default target graphical · multi-user, jupyter enabled · disabled와 active · inactive,
# display-manager active · inactive.
#   SSH_MUX=1(기본)  ssh 접속 하나를 다시 쓴다(12-04 CPU 판: 새 접속마다 로봇 CPU가 몰렸다). 0이면 부를 때마다 새로 접속한다
# 끝 코드: 0 끝남, 1 로봇 쪽 실패 · 멈춤(접속, sudo, 스택이 도는 중, 상태 이상, 명령 실패), 2 인자 오류
set -uo pipefail
[ $# -ge 1 ] && [ $# -le 2 ] || { echo "usage: robot_cpu_trim.sh ROBOT_HOST [show|apply|revert]"; exit 2; }
host=$1
mode=${2:-show}
case $mode in show|apply|revert) ;; *) echo "bad mode: $mode (show, apply, revert)"; exit 2 ;; esac
SSH_MUX=${SSH_MUX-1}
[[ $SSH_MUX == 0 || $SSH_MUX == 1 ]] || { echo "bad SSH_MUX: $SSH_MUX (0 or 1)"; exit 2; }
ASSUME_1204=${REVERT_ASSUME_1204-0}
[[ $ASSUME_1204 == 0 || $ASSUME_1204 == 1 ]] || { echo "bad REVERT_ASSUME_1204: $ASSUME_1204 (0 or 1)"; exit 2; }
mux=()
[ "$SSH_MUX" = 0 ] || mux=(-o ControlMaster=auto -o "ControlPath=${XDG_RUNTIME_DIR:-/tmp}/real_pode_%C" -o ControlPersist=600)
rs() { ssh "${mux[@]}" -o BatchMode=yes -o ConnectTimeout=5 "$host" "cd ~/nav2fleet_real || exit 3; $1"; }

# 로봇 상태 한 줄씩(이름=값). revert가 이 꼴을 읽는다
STATE='echo "jupyter_enabled=$(systemctl is-enabled jupyter.service 2>&1 | head -1)"
echo "jupyter_active=$(systemctl is-active jupyter.service 2>&1 | head -1)"
echo "default_target=$(systemctl get-default 2>&1 | head -1)"
echo "display_manager_active=$(systemctl is-active display-manager.service 2>&1 | head -1)"
echo "gnome_shell_procs=$(pgrep -c -x gnome-shell)"
echo "plymouthd_procs=$(pgrep -c -x plymouthd)"'
APPLY=(
  "sudo -n systemctl disable --now jupyter.service"
  "sudo -n systemctl set-default multi-user.target"
  "sudo -n systemctl stop display-manager.service"
)

# 원격 셸 앞부분(apply · revert 공통): 시작 잠금을 잡고, 스택 검사, sudo 검사. 끝 코드로 이유를 알린다
#   3 폴더 · 잠금 파일을 못 엶, 18 잠금을 못 잡음(start.sh가 시작 중), 10 스택이 돈다, 11 스택이 도는지 모름, 12 sudo 비밀번호
# 스택은 logs/launch.pid의 그룹으로, pid 파일이 없거나 틀려도 launch 이름(pgrep -f)으로 찾는다. 두 검사 모두 끝 코드가 0 · 1이어야 한다
PRE='exec 9> logs/start.lock || exit 3
flock -n 9 || exit 18
if [ -s logs/launch.pid ]; then
  pgrep -g "$(cat logs/launch.pid)" > /dev/null; r=$?
  [ $r = 0 ] && exit 10
  [ $r = 1 ] || { echo "pgrep -g 끝 코드 $r"; exit 11; }
fi
pgrep -f "[r]os2 launch|[r]eal_pode.launch.py" > /dev/null; r=$?
[ $r = 0 ] && exit 10
[ $r = 1 ] || { echo "pgrep -f 끝 코드 $r"; exit 11; }
sudo -n true || exit 12
# 상태 값 검사: default target, jupyter enabled · active, display-manager active
valid() {
  case "$1" in graphical.target|multi-user.target) ;; *) return 1 ;; esac
  case "$2" in enabled|disabled) ;; *) return 1 ;; esac
  case "$3" in active|inactive) ;; *) return 1 ;; esac
  case "$4" in active|inactive) ;; *) return 1 ;; esac
}
get() { printf "%s\n" "$1" | sed -n "s/^$2=//p" | head -1; }'

# apply 본문(원격). 끝 코드 13 상태를 읽지 못함 · 예상 밖, 17 상태 파일을 못 남김, 16 명령 실패
APPLY_BODY='st=$(
'"$STATE"'
)
tgt=$(get "$st" default_target); jen=$(get "$st" jupyter_enabled)
jac=$(get "$st" jupyter_active); dma=$(get "$st" display_manager_active)
valid "$tgt" "$jen" "$jac" "$dma" || {
  echo "멈춤: 상태를 읽지 못했거나 예상 밖이다(default_target=$tgt jupyter_enabled=$jen jupyter_active=$jac display_manager_active=$dma). 아무것도 바꾸지 않았다"
  exit 13; }
[ -e logs/cpu_trim_before.txt ] || { printf "%s\n" "$st" > logs/cpu_trim_before.txt; } || { echo "상태 파일을 남기지 못했다"; exit 17; }
echo "== 바꾸기 전 상태(로봇 logs/cpu_trim_before.txt)"
cat logs/cpu_trim_before.txt'
for c in "${APPLY[@]}"; do
  APPLY_BODY+=$'\n'"echo \"+ $c\"; $c || { echo \"실패: $c (되돌리기: robot_cpu_trim.sh $host revert)\"; exit 16; }"
done

# revert 본문(원격): 저장한 값으로. 끝 코드 14 상태 파일이 없음, 15 상태 파일 값이 빠졌거나 예상 밖, 16 명령 실패
REVERT_BODY='f=logs/cpu_trim_before.txt
if [ -f "$f" ]; then
  st=$(cat "$f")
  tgt=$(get "$st" default_target); jen=$(get "$st" jupyter_enabled)
  jac=$(get "$st" jupyter_active); dma=$(get "$st" display_manager_active)
elif [ "$ASSUME_1204" = 1 ]; then
  tgt=graphical.target; jen=enabled; jac=active; dma=active
  echo "상태 파일이 없다: REVERT_ASSUME_1204=1이라 12-04에 본 상태(graphical.target, jupyter 켬 · 돎, 로그인 화면 켬)로 되돌린다"
else
  echo "상태 파일이 없다: 되돌릴 기준이 없다(12-04에 본 상태로 되돌리려면 REVERT_ASSUME_1204=1). 아무것도 바꾸지 않았다"
  exit 14
fi
valid "$tgt" "$jen" "$jac" "$dma" || {
  echo "멈춤: 상태 파일 값이 빠졌거나 예상 밖이다(default_target=$tgt jupyter_enabled=$jen jupyter_active=$jac display_manager_active=$dma). 아무것도 바꾸지 않았다"
  exit 15; }
sudo -n systemctl set-default "$tgt" || exit 16
# jupyter는 켜짐(enabled)과 돎(active)을 따로 되살린다
if [ "$jen" = enabled ]; then sudo -n systemctl enable jupyter.service || exit 16; else sudo -n systemctl disable jupyter.service || exit 16; fi
if [ "$jac" = active ]; then sudo -n systemctl start jupyter.service || exit 16; else sudo -n systemctl stop jupyter.service || exit 16; fi
# 로그인 화면도 저장값대로(apply 뒤 다시 켜진 것은 끈다)
if [ "$dma" = active ]; then sudo -n systemctl start display-manager.service || exit 16; else sudo -n systemctl stop display-manager.service || exit 16; fi
[ ! -f "$f" ] || mv "$f" "logs/cpu_trim_reverted_$(date +%Y%m%d_%H%M%S).txt"'

echo "== $host 지금 상태"
now=$(rs "$STATE") || { echo "로봇 $host에 ssh가 안 된다"; exit 1; }
echo "$now"

if [ "$mode" = show ]; then
  echo "== apply가 칠 명령(사용자 결정 뒤에만: robot_cpu_trim.sh $host apply)"
  echo "  (바꾸기 전 상태를 logs/cpu_trim_before.txt에 남긴다. 이미 있으면 덮어쓰지 않는다)"
  printf '  %s\n' "${APPLY[@]}"
  echo "== revert가 칠 명령: logs/cpu_trim_before.txt의 default target으로 set-default, jupyter의 켜짐 · 돎을 따로"
  echo "  (enable | disable, start | stop), 로그인 화면도 저장값대로(start | stop display-manager.service). 파일이 없으면 거절한다"
  echo "== 잃는 것: 로봇에서 jupyter 노트북, 모니터를 꽂았을 때의 로그인 화면. ROS 그래프와는 무관하다(cpu_trim README 6절)"
  echo "== plymouthd(멈춘 부팅 화면)는 apply가 끄지 않는다. multi-user.target으로 다시 부팅하면 뜨지 않을 것으로 본다 [추측]"
  echo "보여 주기만 했다: 로봇을 바꾸지 않았다"
  exit 0
fi

if [ "$mode" = apply ]; then body=$APPLY_BODY; else body=$REVERT_BODY; echo "+ 되돌리기"; fi
rs "ASSUME_1204=$ASSUME_1204
$PRE
$body"
rc=$?
case $rc in
  0) ;;
  10) echo "로봇에서 스택(start.sh)이 돈다: stop.sh로 내린 뒤 다시 한다. 아무것도 바꾸지 않았다"; exit 1 ;;
  11) echo "멈춤: 스택이 도는지 알 수 없다(pgrep 오류). 아무것도 바꾸지 않았다"; exit 1 ;;
  12) echo "sudo가 비밀번호를 묻는다: 아무것도 바꾸지 않았다. ssh -t $host로 들어가 'sudo -v'로 한 번 인증한 뒤 다시 한다"; exit 1 ;;
  18) echo "멈춤: start.sh가 시작 중이거나 다른 robot_cpu_trim이 logs/start.lock을 잡고 있다. 아무것도 바꾸지 않았다"; exit 1 ;;
  3) echo "멈춤: 로봇의 ~/nav2fleet_real이나 logs/start.lock을 열지 못했다. 아무것도 바꾸지 않았다"; exit 1 ;;
  13|14|15|16|17) echo "$mode 실패(끝 코드 $rc, 위 줄 참고)"; exit 1 ;;
  255) echo "멈춤: ssh 오류(끝 코드 255)로 스택 검사나 변경이 어디까지 갔는지 알 수 없다. robot_cpu_trim.sh $host(보여 주기)로 상태를 본다"; exit 1 ;;
  *) echo "$mode 실패(끝 코드 $rc)"; exit 1 ;;
esac
echo "== $host 바꾼 뒤 상태"
rs "$STATE"
