# 쓰는 법: bash make_profile.sh <트리> — 그 트리의 real_1217.conf로 관제 파라미터를 만들어 이 폴더의 profile.yaml에 둔다(WSL에서)
T=$1; O=$T/results/2026-12-18/early_yield/headless
set -a; source "$T/tools/real_pode/transport_cleaner/real_1217.conf"; set +a
source "$T/tools/real_pode/transport_cleaner/fleet_params.sh"
make_params "$T/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$O/profile.yaml" && echo "$PARAM_KEYS" > "$O/profile_keys.txt" && cat "$O/profile_keys.txt"
