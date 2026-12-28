#!/usr/bin/env bash
# 두 대 장면의 판: two.sh check|main|paircheck|pair|facts|north|south [판 이름 ...]
#   north = N1 ~ N6 · south = S1 ~ S6: facts와 같고 pode2의 뒤에 상자를 하나 더 둔다(README.md 10절)
#   facts = F1 ~ F6: pair와 같고 agent_facts만 켠다(results/2026-12-28/agent_facts/README.md)
#   paircheck = J1(점검, 세지 않음) · pair = P1 ~ P6(README.md 8 · 9절). P LLM(두 로봇을 함께 움직이는 agent_pair를 켬) · J 손 답
#   앞 묶음(시한 12초, 8.4절)은 twocheck5 · twopode4에 있다
# 앞 장면(README.md 2절 · 7.2절. 앞 묶음은 twocheck · twopode, twocheck2 · twopode2에, 어긋난 점검은 twocheck3에 있다)
#   check = H1 R9 C9(점검, 세지 않음) · main = R1 C1 C2 R2 C3 C4 R3 C5 C6 Z1 Z2 Z3. R 지금 규칙(두 대) · C LLM(두 대) · Z LLM(뒤 로봇 없음) · H 손 답(두 대)
#   무효면 b · c를 붙여 두 번까지 다시 돈다. 세 번 다 무효인 번호가 둘 잇달아 나오면 멈춘다. LLM 판 앞에서는 키를 확인하고 남은 돈으로 요청 상한을 정한다(모두 100달러: 사용자 지시 12-25. 한 판은 20번까지)
#   모든 판을 천장 카메라로 녹화한다(FILM=1): 칸마다 같은 조건이고, 어느 판이 풀릴지 미리 알 수 없다
HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); GZ=$(readlink -f "$HERE/../../2026-12-22/agent_gz"); ARMS=$(readlink -f "$HERE/../../2026-12-23/agent_arm"); SPOTS=$(readlink -f "$HERE/../../2026-12-23/tight_spots")
MODE=$1; shift
case $MODE in check) ROOT=twocheck4 NAMES="H1 R9 C9" ;; main) ROOT=twopode3 NAMES="R1 C1 C2 R2 C3 C4 R3 C5 C6 Z1 Z2 Z3" ;;
  paircheck) ROOT=twocheck6 NAMES=J1 ;; pair) ROOT=twopode5 NAMES="P1 P2 P3 P4 P5 P6" ;; facts) ROOT=twofacts2 NAMES="F1 F2 F3 F4 F5 F6" ;;
  north) ROOT=twonorth NAMES="N1 N2 N3 N4 N5 N6" ;; south) ROOT=twosouth NAMES="S1 S2 S3 S4 S5 S6" ;; *) echo "usage: two.sh check|main|paircheck|pair|facts|north|south [runs]"; exit 2 ;; esac
[ $# -gt 0 ] || set -- $NAMES
export GZ_OUT=${GZ_OUT:-$HOME/gz_runs/$ROOT} SRC=${SRC:-$HOME/gg_build/tight/src} RUN_MAX_S=${RUN_MAX_S:-420} AGENT_ENV_DIR=${AGENT_ENV_DIR:-$HOME/.config/pode_agent} LIMIT_USD=100 FILM=${FILM:-1}
export VISION_STANDIN_CMD="python3 $SPOTS/no_people.py"  # 카메라 대역: 보이는 사람 없음
for run; do [[ $run =~ ^[RCZHPJFNS][1-9]$ ]] || { echo "not a run name: $run"; exit 2; }; done
mkdir -p "$GZ_OUT"; PARAMS=$SRC/pc/fleet_core/fleet_core/data/fleet_params.yaml
setsid bash "$ARMS/guard.sh" $$ >> "$GZ_OUT/guard.log" 2>&1 < /dev/null &
/mnt/c/Windows/System32/wsl.exe -u root -e sh "$ARMS/drop_cache.sh" $$ >> "$GZ_OUT/drop_cache.log" 2>&1 < /dev/null &
dead=0; broke=
for run; do
  export FACTS=  # 판마다 다시 정한다: F 뒤의 P에 켠 채로 넘어가지 않게
  case ${run:0:1} in R) arm=rule scene=two ;; C) arm=choose scene=two ;; Z) arm=choose scene=one ;; H) arm=hand scene=two ;; P) arm=choose scene=pair ;; F) arm=choose scene=pair; export FACTS=1 ;; N) arm=choose scene=north; export FACTS=1 ;; S) arm=choose scene=south; export FACTS=1 ;; J) arm=hand scene=pair ;; esac
  [ $arm != choose ] || [ -z "$broke" ] || { echo "== $run skipped: $broke"; continue; }
  ok=
  for again in "" b c; do
    name=$run$again; [ ! -e "$GZ_OUT/$name" ] || { echo "$name already there"; exit 2; }
    if [ $arm = choose ]; then
      "${AGENT_VENV:-$HOME/.venvs/agent-recovery}/bin/python" "$ARMS/key_check.py" "$AGENT_ENV_DIR" || { broke="the key was refused"; break; }
      python3 "$SPOTS/judge4.py" --cap "$GZ_OUT" "$PARAMS" || { broke="the money limit"; break; }
    fi
    for try in $(seq 30); do SCENE=$scene bash "$GZ/run.sh" "$name" A 1 $arm; rc=$?; [ $rc = 3 ] || break; sleep 20; done
    [ $rc = 0 ] || { echo "$name: run.sh failed ($rc)"; exit 1; }
    said=$(python3 "$HERE/judge2.py" --why "$GZ_OUT/$name") || said="the judge failed"
    echo "== $name ${said:-ok} $(date +%T)"; [ -n "$said" ] || { ok=1; dead=0; break; }
    [[ $arm != choose || ! $said =~ "API refused"|"fake answers" ]] || { broke=$said; break; }
    sleep 10
  done
  if [ $arm = choose ] && [ -n "$broke" ]; then echo "== the LLM runs stop at $run: $broke"
  elif [ -z "$ok" ]; then echo "== $run: no valid run"; dead=$((dead + 1)); [ $dead -lt 2 ] || { echo "two in a row without a valid run: stopped"; exit 5; }; fi
  sleep 10  # 다른 창의 작업이 먼저 잠금을 잡을 틈
done
[[ ! $MODE =~ ^(main|pair|facts|north|south)$ ]] || python3 "$HERE/judge2.py" --table "$GZ_OUT"
echo "TWO DONE $MODE $(date +%T)"
