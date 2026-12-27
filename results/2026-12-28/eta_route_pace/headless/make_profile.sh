# 쓰는 법: make_profile.sh <트리> — real_1217.conf로 관제 파라미터를 만들어 이 폴더의 profile.yaml에 둔다(WSL에서)
T=$1; O=$T/results/2026-12-28/eta_route_pace/headless
set -a; source "$T/tools/real_pode/transport_cleaner/real_1217.conf"; set +a
source "$T/tools/real_pode/transport_cleaner/fleet_params.sh"
make_params "$T/pc/fleet_core/fleet_core/data/fleet_params.yaml" "$O/profile.yaml" && echo "$PARAM_KEYS" > "$O/profile_keys.txt" && cat "$O/profile_keys.txt" || exit 1
for want in "clean_hold_eta: true" "eta_from_plan: true" "plan_split: false"; do
  grep -q "^$want\( \|$\)" "$O/profile.yaml" || { echo "profile.yaml에 '$want'가 없다" >&2; exit 1; }
done
