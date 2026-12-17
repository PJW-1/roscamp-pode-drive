#!/usr/bin/env bash
# 팀원 회피 작업본 사본(CPU 줄이기만 더한 것)의 커밋된 HEAD를 새 pode3의 ~/ifp_1217_avoid로 보낸다.  deploy_avoid.sh REPO
# 키트의 deploy.sh는 쓰지 않는다: 볼트 거르기 파일을 pode/podeamr에서 꺼내는데 이 저장소에는 그 폴더가 없다
set -euo pipefail
repo=$1 here=$(dirname "$(readlink -f "$0")") host=pinky@192.168.0.11
export IFP_DIR=ifp_1217_avoid PATH=$here/bin:$PATH
[ "$(ssh -o BatchMode=yes "$host" 'echo $HOME')" = /home/pinky/ifp_1217_avoid ] || { echo "HOME wrapper not working"; exit 1; }
tmp=$(mktemp -d); trap 'rm -rf -- "$tmp"' EXIT
git -C "$repo" archive HEAD | tar -x -C "$tmp"
for d in interfaces pode; do rsync -a --no-times --checksum --delete "$tmp/$d/" "$host:~/nav2fleet_ws/src/$d/"; done
rsync -a "$tmp/tools/real_pode/" "$host:~/nav2fleet_real/"
rsync -a "$tmp/entry/" "$host:~/"
ssh "$host" "echo $(git -C "$repo" rev-parse --short HEAD) > ~/nav2fleet_ws/src/SOURCE_COMMIT"
(cd "$tmp" && find interfaces pode -type f -print0 | LC_ALL=C sort -z | xargs -0 md5sum) > "$tmp.want"
(cd "$tmp/tools/real_pode" && find . -type f -print0 | LC_ALL=C sort -z | xargs -0 md5sum) >> "$tmp.want"
ssh "$host" 'cd ~/nav2fleet_ws/src && md5sum -c --quiet - ' < <(grep -v "  \./" "$tmp.want") && \
  ssh "$host" 'cd ~/nav2fleet_real && md5sum -c --quiet -' < <(grep "  \./" "$tmp.want") && echo "md5 same: $(wc -l < "$tmp.want") files"
rm -f "$tmp.want"
