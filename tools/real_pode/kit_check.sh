#!/usr/bin/env bash
# 로봇에 깔린 소스가 저장소 HEAD와 같은지 본다(읽기만):  kit_check.sh ROBOT_HOST [REPO]
# REPO(기본: 이 파일이 든 저장소)의 HEAD에서 deploy.sh가 보내는 패키지 파일 전부와 tools/real_pode 파일 전부의
# md5 목록을 한 값으로 만들어 로봇 것과 견준다. 로봇 키트 폴더의 params · logs · bags처럼 HEAD에 없는 파일은 보지 않는다.
# (방법은 exp/real-follow-wall-amcl-2026-12-04 fw_amcl_real/scripts/common.sh의 kit_sum과 같다)
#   EXTRA_PKGS="pode/pode_follow_wall"  deploy.sh 목록 밖에서 손으로 보낸 패키지도 함께 본다
#   SSH_MUX=1(기본)  ssh 접속 하나를 다시 쓴다. 0이면 부를 때마다 새로 접속한다
# "같음"은 소스 파일 내용이 HEAD와 같다는 뜻뿐이다. 빌드 · 설치물(install)이 새것이라는 뜻이 아니다.
# 끝 코드: 0 같음, 1 다름 · 접속 실패 · 목록 못 만듦, 2 인자 오류
set -uo pipefail
[ $# -ge 1 ] && [ $# -le 2 ] || { echo "usage: kit_check.sh ROBOT_HOST [REPO]"; exit 2; }
host=$1
repo=${2:-$(git -C "$(dirname "$(readlink -f "$0")")" rev-parse --show-toplevel)}
SSH_MUX=${SSH_MUX-1}
[[ $SSH_MUX == 0 || $SSH_MUX == 1 ]] || { echo "bad SSH_MUX: $SSH_MUX (0 or 1)"; exit 2; }
mux=()
[ "$SSH_MUX" = 0 ] || mux=(-o ControlMaster=auto -o "ControlPath=${XDG_RUNTIME_DIR:-/tmp}/real_pode_%C" -o ControlPersist=600)
rs() { ssh "${mux[@]}" -o BatchMode=yes -o ConnectTimeout=5 "$host" "$1"; }

pkgs=$(git -C "$repo" show HEAD:tools/real_pode/deploy.sh | sed -n '/^packages=(/,/)/p' | tr -d '()' \
  | sed 's/packages=//' | xargs) || { echo "HEAD의 deploy.sh를 읽지 못했다"; exit 1; }
pkgs="$pkgs ${EXTRA_PKGS:-}"
kit_files=$(git -C "$repo" ls-tree -r --name-only HEAD tools/real_pode | sed 's#^tools/real_pode/##' | xargs)
# 원격 명령 글에 들어가므로 경로 글자만 받는다
for v in "$pkgs" "$kit_files"; do
  [[ $v =~ ^[A-Za-z0-9_./\ -]+$ ]] || { echo "목록에 받지 않는 글자가 있다: $v"; exit 1; }
done
# 로봇과 PC가 같은 글을 돈다: $1 = 패키지 부모 폴더, $2 = 키트 폴더
sum='LC_ALL=C; export LC_ALL; { (cd "$1" && find $PKGS -type f -not -path "*/__pycache__/*" -print0 | sort -z | xargs -0 md5sum)
  (cd "$2" && md5sum $KIT_FILES); } | md5sum | cut -d" " -f1'

tmp=$(mktemp -d) || exit 1
trap 'rm -rf -- "$tmp"' EXIT
# shellcheck disable=SC2086
git -C "$repo" archive HEAD $pkgs tools/real_pode | tar -x -C "$tmp" || { echo "HEAD에서 꺼내지 못했다"; exit 1; }
pc_sum=$(PKGS=$pkgs KIT_FILES=$kit_files bash -c "$sum" _ "$tmp" "$tmp/tools/real_pode" 2> /dev/null)
head=$(git -C "$repo" rev-parse --short HEAD)
robot_sum=$(rs "PKGS='$pkgs' KIT_FILES='$kit_files' bash -c '$sum' _ ~/nav2fleet_ws/src ~/nav2fleet_real 2> /dev/null")
mark=$(rs 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT 2> /dev/null' | head -1)
echo "host $host  PC HEAD $head  robot SOURCE_COMMIT ${mark:-없음}"
echo "pc $pc_sum  robot ${robot_sum:-없음}"
echo "packages: $pkgs"
if [ -n "$pc_sum" ] && [ "$robot_sum" = "$pc_sum" ]; then
  echo "같음: 로봇 소스 = $head"
  echo "(소스 파일 내용만 견줬다. 빌드 · 설치물이 새것인지는 보지 않는다: colcon build 끝 코드로 따로 본다)"
  exit 0
fi
echo "다름: 로봇 소스가 $head와 다르다(배포 · 빌드를 다시 하거나 EXTRA_PKGS를 본다)"
exit 1
