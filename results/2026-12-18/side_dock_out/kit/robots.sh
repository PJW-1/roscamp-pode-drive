#!/usr/bin/env bash
# 로봇 켜고 끄기: robots.sh start <TAG> | stop | status | md5 | deploy <podeN>
# 정지도 반드시 이 파일로 한다(키트를 바로 부르면 이 시험의 폴더가 아니라 홈의 다른 묶음으로 간다)
set -o pipefail
source "$(dirname "$(readlink -f "$0")")/env.sh"
host_of() { ( source "$CONF"; for p in $HOSTS; do [ "${p%%=*}" = "$1" ] && echo "${p#*=}"; done ); }
case ${1:-} in
  md5) bad=0; for n in pode1 pode2 pode3; do echo "== $n"; "$KIT/md5_check.sh" HEAD "$(host_of $n)" || bad=1; done; exit $bad ;;
  deploy)
    h=$(host_of "${2:-}"); [ -n "$h" ] || { echo "usage: robots.sh deploy pode1|pode2|pode3"; exit 2; }
    mkdir -p "$IT/runs"; exec 9> "$IT/runs/.deploy_$2.lock"; flock 9  # 같은 로봇에 배포 둘이 겹치지 않게
    for p in $IT_DIRS; do
      [ "${p%%=*}" = "${h#*@}" ] || continue
      d=${p#*=}
      # 따로 쓸 폴더를 만들고 제조사 패키지만 연결한다(팀원 폴더는 안 건드린다)
      "${IT_SSH:-/usr/bin/ssh}" -o BatchMode=yes "$h" "mkdir -p ~/$d && { [ -e ~/$d/pinky_pro ] || ln -s ~/pinky_pro ~/$d/pinky_pro; }" || exit 1
    done
    "$IT_REPO/tools/real_pode/deploy.sh" "$h" || exit 1
    git -C "$IT_REPO" rev-parse HEAD | ssh -o BatchMode=yes "$h" 'cat > ~/nav2fleet_ws/src/SOURCE_COMMIT' || exit 1
    ssh -o BatchMode=yes "$h" 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build --parallel-workers 2 --packages-skip pode_turn_band' ;;
  start) [ -z "${IT_LOCAL:-}" ] || { echo "IT_LOCAL이 남아 있다: 로봇을 켜지 않음(unset IT_LOCAL)"; exit 2; }
    it_net || exit 1; export ROS_SUPER_CLIENT=TRUE
    # 비상정지 노드가 없거나 정지 중이면 아무 로봇도 켜지 않는다
    [ "${NO_ESTOP:-0}" = 1 ] && echo "비상정지 없이 시작(NO_ESTOP=1)" || python3 "$IT/estop_check.py" || { echo "아무 로봇도 켜지 않음"; exit 1; }
    exec "$KIT/robots.sh" "$@" ;;
  stop|status) exec "$KIT/robots.sh" "$@" ;;
  *) sed -n 2,3p "$0"; exit 2 ;;
esac
