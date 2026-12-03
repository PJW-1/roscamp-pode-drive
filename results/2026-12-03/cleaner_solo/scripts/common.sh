# 청소 혼자 판(pode2)의 공통 설정 (source로 읽는다)
NS=${NS:-pode2}
here=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")
base=$(dirname "$here")
REPO=$(git -C "$here" rev-parse --show-toplevel)
WS=${WS:-$HOME/gg_build/clean-solo}
runs="$base/runs"
mkdir -p "$runs"
say() { echo "$(date +%T) $*" | tee -a "$runs/run_${TAG:-board}.log"; }
die() { say "멈춤: $*"; exit 1; }
[[ $NS =~ ^[A-Za-z0-9_]+$ ]] || { echo "bad NS: $NS"; exit 2; }
[[ ${TAG:-x} =~ ^[A-Za-z0-9_.-]+$ ]] || { echo "bad TAG: $TAG"; exit 2; }
[ -f "$WS/install/setup.bash" ] || { echo "PC 작업공간이 없다: $WS"; exit 1; }
# 관제와 판 스위치는 SUPER 없이 읽는다(pc_env.sh 머리말)
pcenv() { NAV2FLEET_WS_SETUP="$WS/install/setup.bash" source "$REPO/tools/real_pode/pc_env.sh"; }
