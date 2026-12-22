#!/usr/bin/env bash
# 비교 판의 에이전트 칸 여섯 판(../../2026-12-22/agent_gz/README.md 7절 · 7.6절): AGENT_ENV_DIR=<.env 폴더> arm.sh [판 이름 ...]   기본 A1 B1 A2 B2 A3 B3
# cmp_batch.sh가 못 지키는 것 셋을 여기서 지킨다. 판 도구(agent_gz · agent_pick)는 해시를 견주므로 이 폴더에 따로 둔다
#   1. 넣지 못한 고장(pick.json의 short)이 있는 판은 세지 않고 다시 돈다
#   2. 판마다 시작 전의 기억을 두었다가 세지 않는 판이면 되돌린다
#   3. API가 거절하거나(400 ~ 404: 크레딧 · 키 · 잘못된 요청) 가짜 응답이 섞이면 그 판을 세지 않고 거기서 멈춘다(exit 7)
# 세지 않는 판은 b · c를 붙여 두 번까지 다시 돌고, 그래도 안 되면 멈춘다(exit 5). 같은 까닭의 무효가 두 번 잇달아 나와도 멈춘다(cmp_batch.sh와 같음)
# 한 번에 하나만 띄운다(기억 파일 하나를 이어 쓴다). 기억은 빈 채로 A1에서 시작한다. 나누어 돌 때는 남은 판 이름만 준다(기억을 이어 쓴다)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); GZ=$(readlink -f "$HERE/../../2026-12-22/agent_gz")
export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/agentcmp}
[ -n "${AGENT_ENV_DIR:-}" ] || { echo "set AGENT_ENV_DIR to the folder of .env"; exit 2; }
AGENT_ENV_DIR=$(readlink -f "$AGENT_ENV_DIR") || exit 2; export AGENT_ENV_DIR  # run.sh가 판 폴더로 옮겨 가므로 절대 경로로
"${AGENT_VENV:-$HOME/.venvs/agent-recovery}/bin/python" "$HERE/key_check.py" "$AGENT_ENV_DIR" || exit  # 거절되는 키로 판을 버리지 않는다
MEM=$GZ_OUT/agent_memory.jsonl; KEEP=$GZ_OUT/memory_before; mkdir -p "$KEEP" || exit 1
# 시작 전 기억이 없던 판은 .none으로 적는다: 적어 둔 것이 있을 때만 되돌리거나 지운다
keep() { rm -f "$KEEP/$1.jsonl" "$KEEP/$1.none"; if [ -e "$MEM" ]; then cp "$MEM" "$KEEP/$1.jsonl"; else : > "$KEEP/$1.none"; fi; }
restore() { if [ -e "$KEEP/$1.jsonl" ]; then cp "$KEEP/$1.jsonl" "$MEM"; elif [ -e "$KEEP/$1.none" ]; then rm -f "$MEM"; else false; fi || { echo "$1: the memory could not be put back"; exit 1; }; }
last=
for base in ${*:-A1 B1 A2 B2 A3 B3}; do
  CMP=$(sed -n "s/^$base  *//p" "$GZ/cmp_plan.txt"); [ -n "$CMP" ] || { echo "no plan for $base"; exit 2; }
  [ "$base" != A1 ] || [ ! -e "$MEM" ] || { echo "$MEM is there: A1 starts from an empty memory"; exit 2; }
  ok=
  for again in "" b c; do
    name=G$base$again
    [ ! -e "$GZ_OUT/$name" ] || { echo "$name already there"; exit 2; }
    keep "$name" || { echo "$name: the memory could not be kept"; exit 1; }
    for try in $(seq 30); do  # 잠금 없이 도는 다른 Gazebo가 있으면 run.sh는 판 폴더를 만들기 전에 3으로 거절한다: 기다렸다 다시
      CMP=$CMP bash "$GZ/run.sh" "$name" "${base:0:1}" "${base:1:1}" agent; rc=$?; [ $rc = 3 ] || break; sleep 20
    done
    [ $rc = 0 ] || { echo "$name: run.sh failed ($rc)"; restore "$name"; exit 1; }
    python3 "$HERE/check_run.py" "$GZ_OUT/$name"; rc=$?
    said=$(python3 "$GZ/compare.py" --why "$GZ_OUT" "$name") || said="the judge failed"
    echo "== $name ${said:-ok} check $rc $(date +%T)"
    [ -z "$said" ] && [ $rc = 0 ] && { ok=1; last=; break; }
    [ ! -e "$MEM" ] || cp "$MEM" "$KEEP/$name.after_uncounted.jsonl"
    restore "$name"
    [ $rc != 7 ] || { echo "the API refused (credit, key or request) or the answers were fake: stopped at $name"; exit 7; }
    said=$(echo "$said" | sed 's/[-0-9.][-0-9.]*/#/g')  # 숫자를 지워 같은 까닭끼리 같게
    [ -z "$said" ] || [ "$said" != "$last" ] || { echo "same invalid reason twice in a row: stopped"; exit 5; }
    last=$said; sleep 20
  done
  [ -n "$ok" ] || { echo "$base: no valid run, stopped"; exit 5; }
  sleep 20  # 다른 창의 작업이 먼저 잠금을 잡을 틈
done
echo "agent arm done $(date +%T)"
