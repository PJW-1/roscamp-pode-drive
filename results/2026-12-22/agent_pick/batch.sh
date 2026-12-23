#!/usr/bin/env bash
# batch.sh <rule|hand> <자리 번호 1~3> <판 이름> "<후보 차례>"   고르는 판 하나(README.md 3절). 무효면 이름에 b를 붙여 한 번 더
# 한 판은 900 s에서 끊는다: gz sim이 1초에 약 10.5 MB씩 늘어 1000 s 남짓에 메모리 정지(남은 1800 MB)에 닿는다. 후보는 한 판에 넷까지 준다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export SRC=$HOME/gg_build/agentpick/src GZ_OUT=${GZ_OUT:-$HOME/gz_runs/agentpick} PICK=$4 RUN_MAX_S=${RUN_MAX_S:-900}
for name in "$3" "${3}b"; do
  bash "$HERE/../agent_gz/run.sh" "$name" A "$2" "$1" || exit 1
  python3 -c 'import json, sys; sys.exit(bool(json.load(open(sys.argv[1]))["bad"]))' "$GZ_OUT/$name/pick.json" && break
  sleep 30  # 다른 창의 작업이 먼저 잠금을 잡을 틈
done
