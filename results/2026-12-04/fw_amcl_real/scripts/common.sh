# FollowWall amcl 후보 실물 판(12-04, pode2)의 공통 설정 (source로 읽는다)
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
here=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
# 기록 폴더(가짜 실행은 FW_BASE로 다른 곳에 쓴다)
base=${FW_BASE:-$(dirname "$here")}
REPO=${REPO:-$(git -C "$here" rev-parse --show-toplevel)}
# PC 작업공간: 이 브랜치를 빌드한 곳(fleet_interfaces, fleet_core, fleet_manager, iponic_bringup, pode_follow_wall)
WS=${WS:-$HOME/gg_build/fw-amcl-real}
out="$base/robot"
runs="$base/runs"
mkdir -p "$out/logs" "$runs"
say() { echo "$(date +%T) $*" | tee -a "$runs/run_${TAG:-board}.log"; }
die() { say "멈춤: $*"; exit 1; }
# 원격 명령 문자열에 들어가는 값은 이름 글자만 받는다
for _v in "$NS" "${TAG:-x}"; do
  [[ $_v =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad name: $_v"; exit 2; }
done
# 원격 명령은 키트 폴더에서 돈다
rs() { ssh -o BatchMode=yes -o ConnectTimeout=5 "$R" "cd ~/nav2fleet_real || exit 1; $1"; }
# ros2 명령 터미널(디스커버리 서버 SUPER 클라이언트)
pcenv() { SUPER=1 NAV2FLEET_WS_SETUP="$WS/install/setup.bash" source "$REPO/tools/real_pode/pc_env.sh"; }
# 관제 · 판 스위치(SUPER 없이, pc_env.sh 머리말)
pcenv_fleet() { NAV2FLEET_WS_SETUP="$WS/install/setup.bash" source "$REPO/tools/real_pode/pc_env.sh"; }
# 로봇 키트가 이 저장소 HEAD와 같은지: deploy.sh가 보내는 패키지 파일 전부와 HEAD의 tools/real_pode 파일 전부의
# md5 목록을 한 값으로 만든다(로봇 키트 폴더의 params · logs · bags처럼 HEAD에 없는 파일은 보지 않는다)
kit_pkgs() { git -C "$REPO" show HEAD:tools/real_pode/deploy.sh | sed -n '/^packages=(/,/)/p' | tr -d '()' \
  | sed 's/packages=//' | xargs; }
kit_files() { git -C "$REPO" ls-tree -r --name-only HEAD tools/real_pode | sed 's#^tools/real_pode/##' | xargs; }
# 목록 만들기(로봇과 PC가 같은 글을 돈다): $1 = 패키지 부모 폴더, $2 = 키트 폴더
KIT_SUM='LC_ALL=C; export LC_ALL; { (cd "$1" && find $PKGS -type f -not -path "*/__pycache__/*" -print0 | sort -z | xargs -0 md5sum)
  (cd "$2" && md5sum $KIT_FILES); } | md5sum | cut -d" " -f1'
kit_sum_pc() {
  local tmp s
  tmp=$(mktemp -d) || return 1
  # shellcheck disable=SC2046
  git -C "$REPO" archive HEAD $(kit_pkgs) tools/real_pode | tar -x -C "$tmp" || { rm -rf "$tmp"; return 1; }
  s=$(PKGS=$(kit_pkgs) KIT_FILES=$(kit_files) bash -c "$KIT_SUM" _ "$tmp" "$tmp/tools/real_pode")
  rm -rf "$tmp"; echo "$s"
}
kit_sum_robot() {
  rs "PKGS='$(kit_pkgs)' KIT_FILES='$(kit_files)' bash -c '$KIT_SUM' _ ~/nav2fleet_ws/src ~/nav2fleet_real"
}
# 로봇 시계 − PC 시계(s). ssh 왕복의 가운데로 잰다(오차는 왕복 절반 안)
clock_offset() {
  local a b r
  a=$(date +%s.%N); r=$(rs 'date +%s.%N'); b=$(date +%s.%N)
  [[ $r =~ ^[0-9]+\.[0-9]+$ ]] || return 1
  python3 -c "import sys; a, r, b = map(float, sys.argv[1:]); print(f'{r - (a + b) / 2:+.3f} {(b - a) / 2:.3f}')" "$a" "$r" "$b"
}
