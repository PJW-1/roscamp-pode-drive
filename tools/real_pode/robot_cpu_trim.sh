#!/usr/bin/env bash
# 로봇 CPU 줄이기 후보 둘(exp/cpu-trim-2026-12-04 results/2026-12-04/cpu_trim/README.md 6절):
#   jupyter-notebook 서비스(부팅 직후 15 %, 뒤에 4 ~ 5 %), 데스크톱(gdm 로그인 화면 · gnome-shell, 약 7 ~ 12 %)
# PC에서 친다:
#   robot_cpu_trim.sh ROBOT_HOST          보여 주기만(기본). 지금 상태와 apply · revert가 칠 명령을 보인다. 로봇을 바꾸지 않는다
#   robot_cpu_trim.sh ROBOT_HOST apply    끈다(사용자 결정 뒤에만). 바꾸기 전 상태를 로봇 ~/nav2fleet_real/logs/cpu_trim_before.txt에 남긴다
#   robot_cpu_trim.sh ROBOT_HOST revert   그 파일대로 되돌린다(파일이 없으면 12-04에 본 상태: graphical.target, jupyter 켬)
# apply · revert는 로봇에서 스택(start.sh)이 돌면 거절한다. sudo가 비밀번호를 물으면 아무것도 바꾸지 않고 끝낸다.
#   SSH_MUX=1(기본)  ssh 접속 하나를 다시 쓴다(12-04 CPU 판: 새 접속마다 로봇 CPU가 몰렸다). 0이면 부를 때마다 새로 접속한다
# 끝 코드: 0 끝남, 1 로봇 쪽 실패(접속, sudo, 스택이 도는 중, 명령 실패), 2 인자 오류
set -uo pipefail
[ $# -ge 1 ] && [ $# -le 2 ] || { echo "usage: robot_cpu_trim.sh ROBOT_HOST [show|apply|revert]"; exit 2; }
host=$1
mode=${2:-show}
case $mode in show|apply|revert) ;; *) echo "bad mode: $mode (show, apply, revert)"; exit 2 ;; esac
SSH_MUX=${SSH_MUX-1}
[[ $SSH_MUX == 0 || $SSH_MUX == 1 ]] || { echo "bad SSH_MUX: $SSH_MUX (0 or 1)"; exit 2; }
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
# 되돌리기: 저장한 값(없으면 12-04에 본 값)으로
REVERT='f=logs/cpu_trim_before.txt
tgt=graphical.target; jen=enabled; jac=active; dma=active
if [ -f "$f" ]; then
  tgt=$(sed -n "s/^default_target=//p" "$f"); jen=$(sed -n "s/^jupyter_enabled=//p" "$f")
  jac=$(sed -n "s/^jupyter_active=//p" "$f"); dma=$(sed -n "s/^display_manager_active=//p" "$f")
else
  echo "저장한 상태 파일이 없다: 12-04에 본 상태(graphical.target, jupyter 켬, 로그인 화면 켬)로 되돌린다"
fi
case $tgt in graphical.target|multi-user.target) ;; *) echo "모르는 default target: $tgt"; exit 1 ;; esac
sudo -n systemctl set-default "$tgt" || exit 1
# jupyter는 켜짐(enabled)과 돎(active)을 따로 되살린다
case $jen in
  enabled) sudo -n systemctl enable jupyter.service || exit 1 ;;
  disabled) sudo -n systemctl disable jupyter.service || exit 1 ;;
esac
case $jac in
  active) sudo -n systemctl start jupyter.service || exit 1 ;;
  inactive) sudo -n systemctl stop jupyter.service || exit 1 ;;
esac
if [ "$dma" = active ]; then sudo -n systemctl start display-manager.service || exit 1; fi
[ ! -f "$f" ] || mv "$f" "logs/cpu_trim_reverted_$(date +%Y%m%d_%H%M%S).txt"'
# 끝 코드: 0 돈다, 1 없다, 그 밖(ssh 255, 폴더 없음 3, pgrep 오류 2)은 모른다. pid 파일이 없거나 틀려도 launch 이름으로 찾는다
STACK_UP='if [ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null; then exit 0; fi
pgrep -f "[r]os2 launch|[r]eal_pode.launch.py" > /dev/null'

echo "== $host 지금 상태"
now=$(rs "$STATE") || { echo "로봇 $host에 ssh가 안 된다"; exit 1; }
echo "$now"

if [ "$mode" = show ]; then
  echo "== apply가 칠 명령(사용자 결정 뒤에만: robot_cpu_trim.sh $host apply)"
  echo "  (바꾸기 전 상태를 logs/cpu_trim_before.txt에 남긴다. 이미 있으면 덮어쓰지 않는다)"
  printf '  %s\n' "${APPLY[@]}"
  echo "== revert가 칠 명령: logs/cpu_trim_before.txt의 default target으로 set-default, jupyter의 켜짐 · 돎을 따로"
  echo "  (enable | disable, start | stop), 로그인 화면이 돌았으면 start display-manager.service"
  echo "== 잃는 것: 로봇에서 jupyter 노트북, 모니터를 꽂았을 때의 로그인 화면. ROS 그래프와는 무관하다(cpu_trim README 6절)"
  echo "== plymouthd(멈춘 부팅 화면)는 apply가 끄지 않는다. multi-user.target으로 다시 부팅하면 뜨지 않을 것으로 본다 [추측]"
  echo "보여 주기만 했다: 로봇을 바꾸지 않았다"
  exit 0
fi

rs "$STACK_UP"; rc=$?
case $rc in
  0) echo "로봇에서 스택(start.sh)이 돈다: stop.sh로 내린 뒤 다시 한다. 아무것도 바꾸지 않았다"; exit 1 ;;
  1) ;;
  *) echo "멈춤: 스택이 도는지 알 수 없다(검사 끝 코드 $rc, 255는 ssh 오류). 아무것도 바꾸지 않았다"; exit 1 ;;
esac
rs 'sudo -n true' || {
  echo "sudo가 비밀번호를 묻는다: 아무것도 바꾸지 않았다. ssh -t $host로 들어가 'sudo -v'로 한 번 인증한 뒤 다시 한다"
  exit 1; }

if [ "$mode" = apply ]; then
  rs "[ -e logs/cpu_trim_before.txt ] || { $STATE; } > logs/cpu_trim_before.txt" || { echo "상태 파일을 남기지 못했다"; exit 1; }
  echo "== 바꾸기 전 상태(로봇 logs/cpu_trim_before.txt)"
  rs 'cat logs/cpu_trim_before.txt'
  for c in "${APPLY[@]}"; do
    echo "+ $c"
    rs "$c" || { echo "실패: $c (되돌리기: robot_cpu_trim.sh $host revert)"; exit 1; }
  done
else
  echo "+ 되돌리기"
  rs "$REVERT" || { echo "되돌리기 실패"; exit 1; }
fi
echo "== $host 바꾼 뒤 상태"
rs "$STATE"
