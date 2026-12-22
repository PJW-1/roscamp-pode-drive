#!/usr/bin/env bash
# batch.sh <rule|hand> <자리 번호 1~3> <판 이름> "<후보 차례>"   고르는 판 하나(README.md 3절). 무효면 이름에 b를 붙여 한 번 더
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
export SRC=$HOME/gg_build/agentpick/src GZ_OUT=${GZ_OUT:-$HOME/gz_runs/agentpick} PICK=$4 RUN_MAX_S=${RUN_MAX_S:-3300}
for name in "$3" "${3}b"; do
  bash "$HERE/../agent_gz/run.sh" "$name" A "$2" "$1" || exit 1
  python3 -c 'import json, sys; sys.exit(bool(json.load(open(sys.argv[1]))["bad"]))' "$GZ_OUT/$name/pick.json" && break
done
