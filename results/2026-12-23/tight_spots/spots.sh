#!/usr/bin/env bash
# 새 자리의 판(README.md 3 · 4절, 셋째 비교는 ../backup_then_ai/README.md): AGENT_ENV_DIR=<.env 폴더> spots.sh screen|four|three|nine|check|redo [판 이름 ...]
#   판 이름 = 칸 글자 + 번호 1 ~ 6: R 지금 규칙 · K 10 cm 후진 · M 정해 둔 움직임 · G AI · S 확인용 10 cm 후진 · H 손으로 짠 움직임 · E 탈출 RL만 · C 10 cm 후진 먼저 → AI가 고름(탈출 RL 포함). 배치는 번호 차례로 1 2 3 1 2 3
#   고장 차례는 plan.txt(홀수 번호 · 짝수 번호), screen에서 PLAN을 주면 그것(예비 자리를 확인할 때). 무효면 b · c를 붙여 두 번까지 다시 돈다. 세 번 다 무효인 번호가 둘 잇달아 나오면 도구 문제로 보고 멈춘다
#   AI 판 앞에서는 키를 확인하고, 쓴 돈을 더해 남은 돈으로 그 판의 요청 상한을 정한다. 다섯 번을 물을 돈이 안 남거나, API가 거절하거나, 가짜 응답이 섞이면 AI 칸만 멈춘다
#   four · three는 plan.txt에서 확인 판(SCREEN, 기본 ~/gz_runs/tightpick)을 통과하지 못한 자리를 빼고 돈다(쓴 차례는 $GZ_OUT/plan.txt)
#   nine(README.md 7절): 자리는 cases9.yaml, 차례는 plan9.txt. R 세 판을 먼저 돌고, R이 한 번이라도 스스로 빠져나온 자리를 뺀 차례로 E · C를 돈다. 남는 자리가 없으면 거기서 끝낸다. AI 비용 상한 1달러
#   check · redo(README.md 8절): 자리는 cases6.yaml, 차례는 plan9.txt. check는 본 판 전 점검(H 손 답 · R 지금 규칙, 끝에 judge4.py --check), redo는 R 세 판과 C 세 판이고 자리를 빼지 않고 모두 넣는다. AI 비용 상한 1달러
#   LAST_START="2026-12-24 13:30"을 주면 그 시각부터는 판을 새로 뜨지 않는다(다시 도는 판도)
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); GZ=$(readlink -f "$HERE/../../2026-12-22/agent_gz"); ARMS=$(readlink -f "$HERE/../agent_arm")
MODE=$1; shift
case $MODE in screen) ROOT=tightpick NAMES="S1 H1 H2 S2 S3 H3" ;; four) ROOT=tight4 NAMES="R1 G1 M1 G2 M2 G3 R2 G4 R3 G5 M3 G6" ;; three) ROOT=tight3 NAMES="E1 C1 C2 E2 E3 C3 C4 E4 E5 C5 C6 E6" ;; nine) ROOT=tight9 NAMES="R1 R2 R3 E1 E2 E3 C1 C2 C3" ;; check) ROOT=tightcheck NAMES="H1 R1" ;; redo) ROOT=tightredo NAMES="R1 R2 R3 C1 C2 C3" ;; *) echo "usage: spots.sh screen|four|three|nine|check|redo [runs]"; exit 2 ;; esac
[ $# -gt 0 ] || set -- $NAMES
case $MODE in nine) CASE=9 ;; check | redo) CASE=6 ;; *) CASE= ;; esac
export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/$ROOT} SRC=${SRC:-$HOME/gg_build/tight/src} PICK_CASES=$HERE/cases$CASE.yaml RUN_MAX_S=${RUN_MAX_S:-900} AGENT_ENV_DIR=${AGENT_ENV_DIR:-$HOME/.config/pode_agent}
for run; do [[ $run =~ ^[RKMGSHEC][1-6]$ ]] && [[ $MODE != nine || $run =~ ^[REC][1-3]$ ]] && [[ $MODE != redo || $run =~ ^[RC][1-3]$ ]] && [[ $MODE != check || $run =~ ^[HR] ]] || { echo "not a run name: $run"; exit 2; }; done
last=; [ -z "${LAST_START:-}" ] || last=$(date -d "$LAST_START" +%s) || { echo "not a time: $LAST_START"; exit 2; }
mkdir -p "$GZ_OUT"; ORDER=$HERE/plan.txt
[ -z "$CASE" ] || { unset PLAN; ORDER=$HERE/plan9.txt; export LIMIT_USD=1.0; }
[[ $MODE = screen || -n $CASE ]] || { unset PLAN; ORDER=$GZ_OUT/plan.txt; python3 "$HERE/judge4.py" --plan "${SCREEN:-$HOME/gz_runs/tightpick}" "$HERE/plan.txt" "$ORDER" || exit 2; }
# 카메라 대역: 모든 칸에서 운반 로봇의 추적을 "보이는 사람 없음"으로 준다(탈출 RL은 추적이 끊기면 쓰지 않는다)
export VISION_STANDIN_CMD="python3 $HERE/no_people.py"
# 셋째 비교의 1.5달러와 9판의 1달러에는 세지 않는 시험 판의 비용도 든다(--cap이 읽는다)
[[ ! $MODE =~ ^(three|nine)$ ]] || { PAID_BEFORE=$(python3 "$HERE/judge4.py" --paid "$HOME/gz_runs/tightsmoke") && [ -n "$PAID_BEFORE" ] || { echo "could not add up the test runs"; exit 2; }; export PAID_BEFORE; echo "the test runs cost $PAID_BEFORE USD"; }
MEM=$GZ_OUT/agent_memory.jsonl; PARAMS=$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml
setsid bash "$ARMS/guard.sh" $$ >> "$GZ_OUT/guard.log" 2>&1 < /dev/null &
/mnt/c/Windows/System32/wsl.exe -u root -e sh "$ARMS/drop_cache.sh" $$ >> "$GZ_OUT/drop_cache.log" 2>&1 < /dev/null &
[[ ! " $* " =~ " "[GC]"1 " || ! -e $MEM ]] || { echo "G1 and C1 must start with an empty memory: $MEM is there"; exit 2; }
# 무효이거나 끊긴 AI 판이 적은 기억은 되돌린다
forget() { [ -n "$asking" ] || return 0; asking=; rm -f "$MEM"; [ ! -e "$GZ_OUT/memory_before.jsonl" ] || cp "$GZ_OUT/memory_before.jsonl" "$MEM"; }
dead=0; broke=; asking=; trap forget EXIT  # bash는 INT · TERM · HUP으로 죽을 때도 이것을 부른다
for run; do
  if [ "$MODE" = nine ] && [ "${run:0:1}" = R ]; then ORDER=$HERE/plan9.txt
  elif [ "$MODE" = nine ] && [ "$ORDER" != "$GZ_OUT/plan.txt" ]; then
    python3 "$HERE/judge4.py" --left "$GZ_OUT" "$HERE/plan9.txt" "$GZ_OUT/plan.txt" || { echo "== $run and the rest are not run: no spot to compare, or not three rule runs"; exit 4; }
    ORDER=$GZ_OUT/plan.txt
  fi
  n=${run:1:1}; plan=${PLAN:-$(sed -n "s/^$([ $((n % 2)) = 1 ] && echo odd || echo even)  *//p" "$ORDER")}
  case ${run:0:1} in R) arm=rule ;; K | S) arm=back ;; M) arm=moves ;; G) arm=agent ;; H) arm=hand ;; E) arm=rl ;; C) arm=choose ;; esac
  ai=; [[ ! $arm =~ ^(agent|choose)$ ]] || ai=1
  [ -z "$ai" ] || [ -z "$broke" ] || { echo "== $run skipped: $broke"; continue; }
  ok=
  for again in "" b c; do
    [ -z "$last" ] || [ "$(date +%s)" -lt "$last" ] || { echo "== $run$again and the rest are not run: past $LAST_START"; break 2; }
    name=$run$again; [ ! -e "$GZ_OUT/$name" ] || { echo "$name already there"; exit 2; }
    if [ -n "$ai" ]; then
      "${AGENT_VENV:-$HOME/.venvs/agent-recovery}/bin/python" "$ARMS/key_check.py" "$AGENT_ENV_DIR" || { broke="the key was refused"; break; }
      python3 "$HERE/judge4.py" --cap "$GZ_OUT" "$PARAMS" || { broke="the money limit"; break; }
      rm -f "$GZ_OUT/memory_before.jsonl"; [ ! -e "$MEM" ] || cp "$MEM" "$GZ_OUT/memory_before.jsonl" || { echo "could not save $MEM"; exit 1; }
      asking=1
    fi
    for try in $(seq 30); do PICK=$plan bash "$GZ/run.sh" "$name" A $(((n - 1) % 3 + 1)) $arm; rc=$?; [ $rc = 3 ] || break; sleep 20; done
    [ $rc = 0 ] || { forget; echo "$name: run.sh failed ($rc)"; exit 1; }
    [ -z "$CASE" ] || cat "$HERE/spots.sh" "$HERE/plan9.txt" "$HERE/no_people.py" | sha1sum > "$GZ_OUT/$name/spots_sha.txt"
    said=$(python3 "$HERE/judge4.py" --why "$GZ_OUT/$name") || said="the judge failed"
    echo "== $name ${said:-ok} $(date +%T)"; [ -n "$said" ] || { ok=1; dead=0; asking=; break; }
    forget
    [[ -z $ai || ! $said =~ "API refused"|"fake answers" ]] || { broke=$said; break; }
    sleep 20
  done
  if [ -n "$ai" ] && [ -n "$broke" ]; then echo "== the AI arm stops at $run: $broke"
  elif [ -z "$ok" ]; then echo "== $run: no valid run"; dead=$((dead + 1)); [ $dead -lt 2 ] || { echo "two in a row without a valid run: stopped"; exit 5; }; fi
  sleep 20  # 다른 창의 작업이 먼저 잠금을 잡을 틈
done
[ "$MODE" != screen ] || python3 "$HERE/judge4.py" --screen "$GZ_OUT"
rc=0; [ "$MODE" != check ] || python3 "$HERE/judge4.py" --check "$GZ_OUT" || rc=6
echo "SPOTS DONE $MODE $(date +%T)"; exit $rc
