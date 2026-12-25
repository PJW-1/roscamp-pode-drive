#!/usr/bin/env bash
# 촬영 장면을 Gazebo에서 5판 돌리고 천장 카메라로 녹화한 뒤 판정한다: run_scene.sh <결과 폴더> [video|video_e5|video_w5]
#   설정은 실물 촬영과 같다: 정책 demohistsym, 통로 먼저 켬, 길 유지 끔, 스캔 거르개 끔(실물 키트는 켜지 않는다)
#   환경 값: RLV_BUILD(작업공간), RLV_ENV(먼저 읽을 환경 파일), RLV_LOCKS(flock으로 쥘 파일들. 비면 잠그지 않는다), BENCH_REPEATS(기본 5)
#   화면의 파란 통로 선은 뺀다: 작업공간에 설치된 월드에서 모양뿐인 path_ 줄을 지운다(소스는 그대로)
source "$(dirname "$(readlink -f "$0")")/../rehearsal/env.sh"; G=$RH/../gz
O=${1:+$(realpath -m "$1")} S=${2:-video}; [ -n "$O" ] && [ ! -e "$O/legs" ] || { echo "usage: run_scene.sh NEW_DIR [video|video_e5|video_w5]"; exit 2; }
fd=(7 6); i=0; for l in ${RLV_LOCKS:-}; do eval "exec ${fd[i]}>>'$l'"; flock -w 86400 "${fd[i]}" || exit 3; i=$((i + 1)); done
if pgrep -f "gz sim" > /dev/null; then echo "다른 Gazebo가 돈다"; exit 3; fi
[ -z "${RLV_ENV:-}" ] || source "$RLV_ENV"
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
source /opt/ros/jazzy/setup.bash; source "$RLV_BUILD/install/${RLV_ENV:+local_}setup.bash" || exit 1
export ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp GZ_PARTITION=rl_video_$$
grep -qi microsoft /proc/version && export GALLIUM_DRIVER=d3d12
python3 - "$G" "$S" <<'P' || exit 1
import sys, yaml, re, math
g, s = sys.argv[1:]; c = open(g + "/../scripts/common.sh", encoding="utf-8").read(); y = yaml.safe_load(open(g + "/scene.yaml", encoding="utf-8"))
v = lambda k: re.search(rf'^{k}="([^"]*)"', c, re.M)[1]
pose = lambda p: [p["x"], p["y"], math.radians(p["yaw_deg"])]
boxes = [[p[0] - w / 2, p[1] - h / 2, p[0] + w / 2, p[1] + h / 2] for m in y["scenarios"]["video"] for p in y["movers"][m]["path"] for w, h, _ in [y["movers"][m]["size"]]]
want = [[*map(float, v("START").split())], [*map(float, v("GOAL").split())], *[[*map(float, b.split(","))] for b in v("BOXES").split()]]
bad = [(a, b) for a, b in zip(want, [pose(y["start"]), pose(y["goal"]), *boxes], strict=True) if any(abs(p - q) > 5e-4 for p, q in zip(a, b, strict=True))]
sys.exit(f"common.sh와 scene.yaml이 다르다: {bad}" if bad else 0)
P
w=$RLV_BUILD/install/fleet_gz_sim/share/fleet_gz_sim/worlds/arena_v7.sdf; sed -i '/<visual name="path_.*<\/visual>$/d' "$w"
mkdir -p "$O/legs"; cd "$O" || exit 1
echo "$S start $(date -Is) script $(cat "$G"/*.sh "$G"/*.py "$G"/scene.yaml | cksum | cut -d' ' -f1) path lines $(grep -c 'visual name="path_' "$w")" | tee -a runs.txt
setsid ros2 launch fleet_gz_sim one_pode.launch.py gui:=false rviz:=false fsm:=false start:=O_IN lidar_noise:=0.003 nav_log_level:=info scan_filter:=false \
  aisle_first:=true plan_keep:=false nav_overrides:="$REPO/sim/fleet_gz_sim/nav_overrides/follow_path_rl_demohistsym.yaml" > launch.log 2>&1 7>&- 6>&- & up=$!
film=
down() { for p in $film $up; do kill -TERM "$p" 2> /dev/null; done; [ -z "$film" ] || wait "$film" 2> /dev/null; kill -INT -- "-$up" 2> /dev/null
  for _ in $(seq 20); do pgrep -g "$up" > /dev/null || break; sleep 1; done; kill -KILL -- "-$up" 2> /dev/null; }
trap down EXIT; trap 'exit 130' INT TERM
ok=0; for _ in $(seq 60); do kill -0 $up 2> /dev/null || break; timeout 10 ros2 lifecycle get /pode1/bt_navigator 2> /dev/null | grep -q '^active' && { ok=1; break; }; sleep 2; done
[ $ok = 1 ] || { echo "Nav2가 뜨지 않았다" | tee -a runs.txt; exit 4; }
sleep 5; python3 "$G/film.py" "$O/film.mp4" > film.log 2>&1 7>&- 6>&- & film=$!
sleep 4; python3 "$G/bench_scene.py" --config "$G/scene.yaml" --scenario "$S" --out "$O/legs" --repeats "${BENCH_REPEATS:-5}" > bench.out 2>&1; rc=$?
echo "bench rc $rc, $(tail -1 bench.out)" | tee -a runs.txt
trap - EXIT; down; tail -1 film.log; python3 "$G/clips.py" "$O" || echo "!! 영상을 자르지 못했다" | tee -a runs.txt
python3 "$G/judge.py" "$O" "${BENCH_REPEATS:-5}" > table.md; rc=$?; cat table.md; echo "$S end $(date -Is) judge rc $rc" | tee -a runs.txt; exit $rc
