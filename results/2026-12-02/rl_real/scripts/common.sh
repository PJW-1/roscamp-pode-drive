# RL 실물 시험 공통 설정 (source로 읽는다)
R=${ROBOT_HOST:-pinky@192.168.0.201}
NS=${NS:-pode2}
POLICY=${POLICY:-store_arena_demohistsym}
REPO=$HOME/ros2camp/wt/rl-real-1202
here=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
base=$(dirname "$here")
out="$base/robot/pode2"
runs="$base/runs"
mkdir -p "$out/logs" "$runs"
say() { echo "$(date +%T) $*" | tee -a "$runs/run_$TAG.log"; }
die() { say "멈춤: $*"; exit 1; }
# 원격 명령은 키트 폴더에서 돈다
# 원격 명령 문자열에 들어가는 값은 이름 글자만 받는다
for _v in "$NS" "$POLICY" "${TAG:-x}"; do
  [[ $_v =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad name: $_v"; exit 2; }
done
rs() { ssh -o BatchMode=yes -o ConnectTimeout=5 "$R" "cd ~/nav2fleet_real || exit 1; $1"; }
pcenv() { SUPER=1 source "$REPO/tools/real_pode/pc_env.sh"; }
