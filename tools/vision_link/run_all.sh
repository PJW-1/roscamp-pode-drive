#!/usr/bin/env bash
# 비전 연결 헤드리스 본판: 장면 넷 × 켬 · 끔 × 5판 + 기록용 stays 켬 2판
# SCENES="robot"처럼 주면 그 장면만 돈다(stays는 빼고)
# 쓰기: tools/vision_link/run_all.sh <결과 폴더> [처음 도메인(기본 91)] [동시 판 수(기본 5)]
set -u
here=$(cd "$(dirname "$0")" && pwd)
out=${1:?결과 폴더} dom=${2:-91} jobs=${3:-5}
mkdir -p "$out"
read -ra scenes <<< "${SCENES:-person robot cart cut}"
list=()
for rep in 1 2 3 4 5; do
  for scene in "${scenes[@]}"; do list+=("$scene 1 $rep" "$scene 0 $rep"); done
done
[ -n "${SCENES:-}" ] || list+=("stays 1 1" "stays 1 2")
worker() {  # 도메인마다 한 판씩 차례로
  local i=$1 n
  for ((n = i; n < ${#list[@]}; n += jobs)); do
    read -r scene link rep <<< "${list[n]}"
    ROS_DOMAIN_ID=$((dom + i)) ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      timeout 330 python3 "$here/run_scene.py" --scene "$scene" --link "$link" --rep "$rep" \
      --out "$out" > "$out/${scene}_${link}_$rep.out" 2>&1 || echo "실패: ${list[n]}"
  done
}
for ((w = 0; w < jobs; w++)); do worker "$w" & done
wait
python3 "$here/tally.py" "$out" --scenes "${scenes[@]}" --csv "$out/runs.csv"
