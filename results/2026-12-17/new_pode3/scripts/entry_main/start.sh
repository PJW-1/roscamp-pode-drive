#!/usr/bin/env bash
# 이 폴더(ifp_…)의 키트를 띄운다. 쓰는 법은 nav2fleet_real/start.sh와 같다.
# 원본 ~/nav2fleet_ws · ~/nav2fleet_real은 건드리지 않고, CPU 줄이기 스위치를 켜서 시작한다(끄려면 예: NAV_LEAN=0 ./start.sh ...)
here=$(dirname "$(readlink -f "$0")")
if pgrep -f '[r]eal_pode.launch.py' > /dev/null; then
  echo "another real_pode stack is already running on this robot; stop it first:"; pgrep -af '[r]eal_pode.launch.py' | cut -c1-150; exit 1
fi
[ "${NO_MOTION:-0}" = 1 ] || export NO_JSP=${NO_JSP:-1} NO_JOINT_STATES=${NO_JOINT_STATES:-1} \
  POSE_RELAY=${POSE_RELAY:-1} WATCHDOG_CPP=${WATCHDOG_CPP:-1} NAV_LEAN=${NAV_LEAN:-1}
HOME=$here exec "$here/nav2fleet_real/start.sh" "$@"
