#!/usr/bin/env bash
# 이 폴더의 시험(WSL). Gazebo · launch는 띄우지 않는다.
#   bash run_tests.sh                       순수 시험(side_pass, 판정 논리, 작은 판 폴더, make_params)
#   OLD_H4_RUN=<옛 H4 판 폴더> OLD_H4_DOMAIN=<그 판 도메인> GZ_INSTALL=<설치본> bash run_tests.sh
#                                           더해 옛 판 폴더 그대로 cs_judge(ROS 환경 · 설치본 source)와 run_cs.sh --dry-run
# Windows Git Bash에서: MSYS_NO_PATHCONV=1 wsl -e bash <이 파일의 /mnt/c/... 경로>
MY=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)
cd "$MY" || exit 1
st=0
bash -n run_cs.sh && echo "run_cs.sh syntax ok" || st=1
python3 -m pytest -q -p no:cacheprovider test_side_pass.py test_cs_judge.py test_make_params.py || st=1
if [ -n "${OLD_H4_RUN:-}" ] && [ -n "${GZ_INSTALL:-}" ]; then
  ( # shellcheck disable=SC1090,SC1091
    source "${W6_ENV:-/mnt/c/Users/pjw/ros2camp/wt/w6_env.sh}" > /dev/null 2>&1
    source "$GZ_INSTALL/local_setup.bash"
    python3 -m pytest -q -s -p no:cacheprovider test_old_run.py ) || st=1
  echo "== run_cs.sh --dry-run 1 with $GZ_INSTALL"
  R=$(mktemp -d) GZ_INSTALL=$GZ_INSTALL bash run_cs.sh --dry-run 1; echo "dry-run rc=$?"
fi
exit $st
