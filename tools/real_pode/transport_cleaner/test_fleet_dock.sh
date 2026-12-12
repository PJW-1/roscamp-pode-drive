#!/usr/bin/env bash
# fleet.sh 시험(도크 앞 자리): 임시 git 저장소에 키트를 복사하고 가짜 ros2(인자만 남김)로 돌린다(ROS · 로봇 안 씀)
# 실물 도킹은 PC 대역(dock_wait_robots)뿐이고 대역은 주차 Dock(P-x)을 거절한다. 그래서 원본 fleet_params.yaml의
# dock_front가 true여도(팀 dev 12-11 동기화 뒤 기본) 관제에 넘기는 사본은 false여야 한다.
# 저장소의 진짜 fleet_core(pc/fleet_core)와 PyYAML이 필요하다
#   test_fleet_dock.sh
set -uo pipefail
here=$(dirname "$(readlink -f "$0")")
# 저장소 맨 위(Windows worktree를 WSL에서 읽으면 git이 .git 포인터를 못 따라가므로 폴더 위치로도 찾는다)
repo0=$(git -C "$here" rev-parse --show-toplevel 2>/dev/null) || repo0=$(cd "$here/../../.." && pwd)
root=$(mktemp -d)
trap 'rm -rf -- "$root"' EXIT
unset GIT_DIR GIT_WORK_TREE
fail=0
ok() { echo "ok   $*"; }
bad() { echo "FAIL $*"; fail=1; }

src_yaml=$repo0/pc/fleet_core/fleet_core/data/fleet_params.yaml
grep -q '^dock_front: true' "$src_yaml" || { echo "준비 실패: $src_yaml에 dock_front: true가 없다"; exit 1; }
mkdir -p "$root/bin" "$root/home"
printf '#!/usr/bin/env bash\nprintf "%%s\\n" "$@" > "$FAKE_ARGV"\n' > "$root/bin/ros2"
chmod +x "$root/bin/ros2"
r=$root/repo
mkdir -p "$r/tools/real_pode/transport_cleaner" "$r/pc/fleet_core/fleet_core/data"
cp "$here"/*.sh "$r/tools/real_pode/transport_cleaner/"
cp "$src_yaml" "$r/pc/fleet_core/fleet_core/data/fleet_params.yaml"
printf 'true\n' > "$r/tools/real_pode/pc_env.sh"   # ROS 대신
git -C "$r" init -q && git -C "$r" add -A &&
  git -C "$r" -c user.name=t -c user.email=t@t commit -qm t || { echo "준비 실패: 임시 저장소"; exit 1; }
export PATH="$root/bin:$PATH" PYTHONPATH="$repo0/pc/fleet_core${PYTHONPATH:+:$PYTHONPATH}" HOME="$root/home"
unset CONF HOSTS CLEANER CLEAN_MAX_LAPS

one() {  # 이름 바퀴수(빈 값이면 기본)
  local tag=$1 laps=$2 argv=$root/argv_$1 out=$root/runs rc
  if [ -n "$laps" ]; then
    FAKE_ARGV=$argv TAG=$tag ROBOTS="pode1 pode2 pode3" OUT=$out CLEAN_MAX_LAPS=$laps \
      bash "$r/tools/real_pode/transport_cleaner/fleet.sh" > "$root/log_$tag" 2>&1; rc=$?
  else
    FAKE_ARGV=$argv TAG=$tag ROBOTS="pode1 pode2 pode3" OUT=$out \
      bash "$r/tools/real_pode/transport_cleaner/fleet.sh" > "$root/log_$tag" 2>&1; rc=$?
  fi
  local p=$out/fleet_params_$tag.yaml want=${laps:-1}
  [ "$rc" = 0 ] && ok "$tag: fleet.sh rc 0" || { bad "$tag: fleet.sh rc $rc"; sed 's/^/     /' "$root/log_$tag"; return; }
  grep -q '^dock_front: false' "$p" && ok "$tag: 사본 dock_front: false" || bad "$tag: 사본 dock_front가 false가 아니다: $(grep '^dock_front' "$p")"
  python3 - "$p" "$want" <<'PY' && ok "$tag: load_params 차이는 바퀴 수 · dock_front뿐" || bad "$tag: load_params 확인"
import sys
from dataclasses import asdict
from fleet_core.common.params import load_params
base, mine = asdict(load_params()), asdict(load_params(sys.argv[1]))
diff = {k for k in base if base[k] != mine[k]}
want = int(sys.argv[2])
expect = {"dock_front"} | ({"clean_max_laps"} if base["clean_max_laps"] != want else set())
if diff != expect or mine["dock_front"] is not False or mine["clean_max_laps"] != want:
    sys.exit(f"diff {diff} expect {expect} dock_front {mine['dock_front']} laps {mine['clean_max_laps']}")
PY
  grep -qx "dock_wait_robots:=pode1 pode2 pode3" "$argv" && grep -qx "params_file:=$p" "$argv" &&
    ok "$tag: launch에 대역 셋과 이 사본" || bad "$tag: launch 인자: $(tr '\n' ' ' < "$argv" 2>/dev/null)"
}
one t_default ""
one t_laps0 0

# 거절: sed가 못 바꾸는 꼴(콜론 뒤 공백 둘)이면 사본에 dock_front가 켜진 채 남는다 → 확인이 막고 launch를 부르지 않아야 한다
sed -i -E 's/^dock_front: true/dock_front:  true/' "$r/pc/fleet_core/fleet_core/data/fleet_params.yaml"
git -C "$r" -c user.name=t -c user.email=t@t commit -qam t2 || { echo "준비 실패: 거절 칸"; exit 1; }
rm -f "$root/argv_t_refuse"
FAKE_ARGV=$root/argv_t_refuse TAG=t_refuse ROBOTS="pode1 pode2 pode3" OUT=$root/runs \
  bash "$r/tools/real_pode/transport_cleaner/fleet.sh" > "$root/log_t_refuse" 2>&1; rc=$?
[ "$rc" != 0 ] && ok "t_refuse: dock_front가 켜진 사본이면 fleet.sh rc $rc" || bad "t_refuse: 켜진 사본인데 rc 0"
[ ! -e "$root/argv_t_refuse" ] && ok "t_refuse: launch를 부르지 않음" || bad "t_refuse: launch를 불렀다"
grep -q "dock_front가 켜져 있다" "$root/log_t_refuse" && ok "t_refuse: 거절 까닭이 찍힘" || bad "t_refuse: 거절 까닭 없음: $(tail -3 "$root/log_t_refuse")"
[ "$fail" = 0 ] && echo "test_fleet_dock: PASS" || echo "test_fleet_dock: FAIL"
exit "$fail"
