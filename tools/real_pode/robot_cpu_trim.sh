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
# systemctl 조회는 값과 끝 코드가 맞아야 받는다(enabled 0, disabled 1, active 0, inactive 3, target 0). 안 맞으면 값 뒤에
# "(끝 코드 N)"을 붙여 예상 밖 값이 된다. 이미 있는 상태 파일이 비었거나 깨졌으면(모르는 줄, 같은 항목 둘, 항목 빠짐, NUL 바이트)
# 또는 그 자리가 보통 파일이 아니면(디렉터리, 심볼릭 링크) apply · revert 모두 바꾸지 않는다. apply 도중 한 명령이 실패하면
# 상태 파일대로 되돌리고 실패로 끝낸다(되돌리기 명령도 실패하면 그 명령을 찍는다. 그 항목은 이미 저장값일 수도 있다).
#   SSH_MUX=1(기본)  ssh 접속 하나를 다시 쓴다(12-04 CPU 판: 새 접속마다 로봇 CPU가 몰렸다). 0이면 부를 때마다 새로 접속한다
# 끝 코드: 0 끝남, 1 로봇 쪽 실패 · 멈춤(접속, sudo, 스택이 도는 중, 상태 이상, 명령 실패), 2 인자 오류,
#          3 apply · revert는 끝났으나 바꾼 뒤 상태를 확인하지 못함(마지막 조회의 ssh 실패나 systemctl 조회 오류)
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
# q: systemctl 조회의 첫 줄. 값과 끝 코드가 안 맞으면(값을 찍고 오류로 끝남 등) "(끝 코드 N)"을 붙인다
STATE='q() { o=$(systemctl "$@" 2>&1); r=$?; o=$(printf "%s\n" "$o" | head -1)
  case "$o:$r" in enabled:0|disabled:1|active:0|inactive:3|*.target:0) echo "$o" ;; *) echo "$o(끝 코드 $r)" ;; esac; }
echo "jupyter_enabled=$(q is-enabled jupyter.service)"
echo "jupyter_active=$(q is-active jupyter.service)"
echo "default_target=$(q get-default)"
echo "display_manager_active=$(q is-active display-manager.service)"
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
get() { printf "%s\n" "$1" | sed -n "s/^$2=//p" | head -1; }
# 상태 파일을 엄격히 읽어 tgt jen jac dma에 넣는다. 빈 파일, 이름=값 꼴이 아닌 줄(빈 줄 포함), 모르는 항목, 같은 항목 둘,
# 필요한 넷 중 빠짐 · 예상 밖 값이면 이유를 찍고 1
load() {
  [ -f "$1" ] && [ -s "$1" ] || { echo "상태 파일 $1이 비었다"; return 1; }
  # bash read는 NUL을 버리므로 NUL이 하나라도 있으면 거절한다
  [ "$(wc -c < "$1")" -eq "$(tr -d "\000" < "$1" | wc -c)" ] || { echo "상태 파일 $1에 NUL 바이트가 있다"; return 1; }
  tgt=; jen=; jac=; dma=; seen=" "
  while IFS= read -r l || [ -n "$l" ]; do
    k=${l%%=*}
    case "$l" in *=*) ;; *) echo "상태 파일 $1의 형식에 안 맞는 줄: [$l]"; return 1 ;; esac
    case "$k" in jupyter_enabled|jupyter_active|default_target|display_manager_active|gnome_shell_procs|plymouthd_procs) ;;
      *) echo "상태 파일 $1의 모르는 항목: [$l]"; return 1 ;; esac
    case "$seen" in *" $k "*) echo "상태 파일 $1에 같은 항목이 둘 이상: $k"; return 1 ;; esac
    seen="$seen$k "
    case "$k" in default_target) tgt=${l#*=} ;; jupyter_enabled) jen=${l#*=} ;;
      jupyter_active) jac=${l#*=} ;; display_manager_active) dma=${l#*=} ;; esac
  done < "$1"
  valid "$tgt" "$jen" "$jac" "$dma" || {
    echo "상태 파일 $1 값이 빠졌거나 예상 밖이다(default_target=$tgt jupyter_enabled=$jen jupyter_active=$jac display_manager_active=$dma)"
    return 1; }
}
# 상태 파일 자리가 있는데(-e 또는 -L) 심볼릭 링크(깨진 것 포함)이거나 보통 파일이 아니면 0
odd_path() { [ -L "$1" ] || { [ -e "$1" ] && [ ! -f "$1" ]; }; }
# tgt jen jac dma대로 되돌린다. 실패해도 나머지를 마저 하고, 실패한 명령을 모두 찍은 뒤 1.
# 명령의 실패만 안다: 실패한 명령의 항목이 이미 저장값일 수도 있다
restore() {
  bad=0
  for c in "set-default $tgt" "$([ "$jen" = enabled ] && echo enable || echo disable) jupyter.service" \
           "$([ "$jac" = active ] && echo start || echo stop) jupyter.service" \
           "$([ "$dma" = active ] && echo start || echo stop) display-manager.service"; do
    echo "+ sudo -n systemctl $c"
    sudo -n systemctl $c || { echo "되돌리기 명령 실패: sudo -n systemctl $c"; bad=1; }
  done
  return $bad
}'

# apply 본문(원격). 끝 코드 13 상태를 읽지 못함 · 예상 밖, 17 상태 파일을 못 남김, 19 이미 있는 상태 파일이 비었거나 깨짐,
# 16 명령 실패(상태 파일대로 되돌림), 20 명령 실패에 되돌리기도 실패
APPLY_BODY='st=$(
'"$STATE"'
)
tgt=$(get "$st" default_target); jen=$(get "$st" jupyter_enabled)
jac=$(get "$st" jupyter_active); dma=$(get "$st" display_manager_active)
valid "$tgt" "$jen" "$jac" "$dma" || {
  echo "멈춤: 상태를 읽지 못했거나 예상 밖이다(default_target=$tgt jupyter_enabled=$jen jupyter_active=$jac display_manager_active=$dma). 아무것도 바꾸지 않았다"
  exit 13; }
f=logs/cpu_trim_before.txt
odd_path "$f" && { echo "멈춤: 상태 파일 자리 $f가 보통 파일이 아니다(디렉터리 · 심볼릭 링크 등). 아무것도 바꾸지 않았다"; exit 19; }
if [ -e "$f" ]; then
  load "$f" || { echo "멈춤: 이미 있는 상태 파일이 비었거나 깨져 되돌릴 기준이 없다(위 줄). 아무것도 바꾸지 않았다"; exit 19; }
else
  printf "%s\n" "$st" > "$f" || { echo "상태 파일을 남기지 못했다"; exit 17; }
  load "$f" || { echo "상태 파일을 남기지 못했다(다시 읽지 못함)"; exit 17; }
fi
echo "== 바꾸기 전 상태(로봇 logs/cpu_trim_before.txt)"
cat "$f"'
for c in "${APPLY[@]}"; do
  APPLY_BODY+=$'\n'"echo \"+ $c\"; $c || { echo \"실패: $c. 상태 파일대로 되돌린다\"; restore && exit 16; exit 20; }"
done

# revert 본문(원격): 저장한 값으로. 끝 코드 14 상태 파일이 없음, 15 상태 파일이 비었거나 깨짐 · 값이 예상 밖, 16 명령 실패
REVERT_BODY='f=logs/cpu_trim_before.txt
odd_path "$f" && { echo "멈춤: 상태 파일 자리 $f가 보통 파일이 아니다(디렉터리 · 심볼릭 링크 등). 아무것도 바꾸지 않았다"; exit 15; }
if [ -f "$f" ]; then
  load "$f" || { echo "멈춤: 상태 파일이 비었거나 깨졌다(위 줄). 아무것도 바꾸지 않았다"; exit 15; }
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
# jupyter는 켜짐(enabled)과 돎(active)을 따로, 로그인 화면도 저장값대로(apply 뒤 다시 켜진 것은 끈다)
restore || exit 16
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
  16) if [ "$mode" = apply ]; then echo "apply 실패: 그때까지 바꾼 것을 상태 파일대로 되돌렸다(위 줄 참고)"
      else echo "revert 실패: 위 '되돌리기 명령 실패' 줄의 명령이 실패했다. 그 항목은 이미 저장값일 수도 있다. 인자 없이 다시 불러(robot_cpu_trim.sh $host) 지금 상태를 보고 정한다"; fi; exit 1 ;;
  20) echo "apply 실패, 되돌리기에서도 명령이 실패했다(위 '되돌리기 명령 실패' 줄). 그 항목은 이미 저장값일 수도 있다. 인자 없이 다시 불러(robot_cpu_trim.sh $host) 지금 상태를 보고 정한다"; exit 1 ;;
  13|14|15|17|19) echo "$mode 실패(끝 코드 $rc, 위 줄 참고)"; exit 1 ;;
  255) echo "멈춤: ssh 오류(끝 코드 255)로 스택 검사나 변경이 어디까지 갔는지 알 수 없다. robot_cpu_trim.sh $host(보여 주기)로 상태를 본다"; exit 1 ;;
  *) echo "$mode 실패(끝 코드 $rc)"; exit 1 ;;
esac
echo "== $host 바꾼 뒤 상태"
after=$(rs "$STATE") || { r=$?; echo "${mode}는 끝났다. 바꾼 뒤 상태를 확인하지 못했다(ssh 끝 코드 $r). robot_cpu_trim.sh $host(보여 주기)로 다시 본다"; exit 3; }
echo "$after"
# 조회 셸은 echo로 끝나 ssh만 되면 0이다. systemctl 조회 오류 표시가 하나라도 있으면 확인한 것이 아니다
case $after in *"(끝 코드 "*)
  echo "${mode}는 끝났다. 바꾼 뒤 상태를 확인하지 못했다(systemctl 조회 오류, 위 줄). robot_cpu_trim.sh $host(보여 주기)로 다시 본다"; exit 3 ;;
esac
