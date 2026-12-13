#!/bin/bash
# 기본 띠 "건너뛰기 모드" 판정 묶음(사용자 12-13 18:30 지시 A2 · A3, 기준 ../clean_avoid_skip/README.md 1절):
# s1b 1, s2 1, s1b 2, s2 2, s3 1, H4 1. clean_avoid 켬, clean_avoid_detour_half_m은 설치본 기본(0 -> 0.185) 그대로.
# 사용: bash run_skip_batch.sh <빌드 이름> <바퀴 real|disc>
#   빌드는 ~/gg_build/rs1210/<이름>/src(git archive로 푼 고정 사본, install 포함). 판 도구도 그 사본 안의 것을 쓴다.
#   판 폴더 ~/gz_runs/cs1213, 묶음 기록 ~/gz_runs/cs1213_batch.log. 실행기가 판마다 무거운 작업 잠금을 쥐고 놓는다.
# 멈춤(사용자 12-13 18:30: "멈추는 경우는 같은 도구 · 안전 실패가 두 번일 때뿐"):
#   도구 실패 = 판정기 tool_error, 판정 모드가 skip이 아님, 실행기 끝 코드 1 · 2(설정 · precheck · 잠금 · 사용법),
#     AMCL z_hit · z_rand가 실물 값과 다름. 묶음에서 두 번이면 멈춘다. 한 번이면 그 판 폴더를 <판>_failN으로 옮기고 다시 돈다.
#   안전 실패 = MEMSTOP, 벽시계 상한으로 끊김(run_meta.txt). 묶음에서 두 번이면 멈춘다. 그 판은 무효(5)라 다시 돈다.
#   무효(5)는 폴더를 <판>_invN으로 옮기고 다시 돈다. 같은 판이 두 번 잇달아 무효면 멈춘다(같은 실패 두 번).
#   불합격(4)은 적고 다음 판으로 간다.
set -u
NAME=${1:?build name}
WHEEL=${2:?wheel real or disc}
case $WHEEL in real|disc) ;; *) echo "wheel must be real or disc, got $WHEEL"; exit 2 ;; esac
SRC=$HOME/gg_build/rs1210/$NAME/src
KIT=$SRC/results/2026-12-13/clean_avoid
export CA_INSTALL=$SRC/install CA_RUNS=$HOME/gz_runs/cs1213 CA_JUDGE_MODE=skip CA_WHEEL=$WHEEL
unset CA_GUI CA_DETOUR_HALF
LOG=$HOME/gz_runs/cs1213_batch.log
TOOL_FAILS=0
SAFETY_FAILS=0
mkdir -p "$CA_RUNS"
say() { echo "$(date -Is) $*" | tee -a "$LOG"; }
[ -f "$CA_INSTALL/setup.bash" ] || { say "no install $CA_INSTALL"; exit 1; }
# 판 전 기준(README 1.1)의 기능 수치가 설치본 기본값과 같은지 본다(사본은 네 키만 바꾼다). (가)의 키는 없어야 한다
PARAMS=$(bash -c 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; source "$1/setup.bash" >/dev/null 2>&1
  python3 -c "import fleet_core.common.params as p; print(p.DEFAULT_PARAMS)"' _ "$CA_INSTALL")
python3 - "$PARAMS" <<'PY' || { say "installed feature numbers differ from README 1.1: batch stops"; exit 1; }
import sys, yaml
d = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
want = {"clean_avoid": False, "clean_avoid_look_m": 0.20, "clean_avoid_margin_m": 0.03,
        "clean_avoid_map_age_s": 3.0, "footprint_radius_m": 0.085,
        "clean_avoid_costmap_topic": "/{robot}/global_costmap/costmap", "clean_avoid_detour_half_m": 0.0,
        "clean_detour_margin_m": 0.20}
bad = {k: d.get(k) for k, v in want.items() if d.get(k) != v}
if "clean_stuck_on_refusal" in d:
    bad["clean_stuck_on_refusal"] = "present (the silent-stop part must not be in this build)"
print("feature numbers", "ok" if not bad else f"differ {bad}", sys.argv[1])
sys.exit(1 if bad else 0)
PY
AM=$(bash -c 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; source "$1/setup.bash" >/dev/null 2>&1
  python3 -c "import fleet_gz_sim.launch_parts as l; m = l.sim_amcl_of(\"\"); print(m, l.SIM_AMCL_VALUES[m])"' _ "$CA_INSTALL" 2>&1)
[ "$AM" = "real {}" ] || { say "installed sim AMCL default is not real with no override ($AM): batch stops"; exit 1; }
say "installed sim AMCL default: $AM"
say "batch start build=$NAME sha=$(cat "$HOME/gg_build/rs1210/$NAME/SHA" 2>/dev/null) kit=$KIT wheel=$WHEEL judge_mode=$CA_JUDGE_MODE"
dom=75
amcl_state() {  # $1 판 폴더 -> match · differ · unread. 읽은 z_hit · z_rand를 실물 값(0.5 · 0.5)과 직접 견준다
  python3 - "$1/amcl_params.json" <<'PY'
import json, math, sys
NAMED = {"z_hit": 0.5, "z_rand": 0.5}
try:
    d = json.load(open(sys.argv[1], encoding="utf-8"))
    read = d.get("read") or {}
    vals = {k: read.get(k) for k in NAMED}
except Exception:
    print("unread"); sys.exit()
if any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in vals.values()):
    print("unread"); sys.exit()
print("match" if all(math.isclose(float(vals[k]), v, rel_tol=0.0, abs_tol=1e-9) for k, v in NAMED.items()) else "differ")
PY
}
judge_field() {  # $1 판 폴더, $2 키 -> judge.json의 그 값(없거나 깨지면 none)
  python3 -c 'import json, sys
try: print(json.load(open(sys.argv[1], encoding="utf-8")).get(sys.argv[2]))
except Exception: print("none")' "$1/judge.json" "$2"
}
move_aside() {  # $1 판 폴더, $2 꼬리(inv · fail)
  local k=1; while [ -e "${1}_$2$k" ]; do k=$((k + 1)); done
  mv "$1" "${1}_$2$k" && say "moved to ${1}_$2$k"
}
tool_fail() {  # $1 까닭. 두 번째면 1(멈춤)
  TOOL_FAILS=$((TOOL_FAILS + 1)); say "tool failure $TOOL_FAILS: $1"
  [ $TOOL_FAILS -lt 2 ] || { say "tool failure twice in this batch: batch stops"; return 1; }
}
run_one() {  # $1 종류(s1b|s2|s3|h4) $2 번호
  local kind=$1 num=$2 out rc invalid_tries=0 v m
  if [ "$kind" = h4 ]; then out=$CA_RUNS/h4/${num}_on; else out=$CA_RUNS/${kind}_$num; fi
  if [ -e "$out" ]; then
    v=$(judge_field "$out" verdict)
    if { [ "$v" = pass ] || [ "$v" = fail ]; } && [ "$(amcl_state "$out")" = match ]; then say "$kind $num already judged ($v), skip"; return 0; fi
    say "$kind $num folder exists (verdict $v): move it aside by hand, batch stops"; return 1
  fi
  while :; do
    dom=$(( dom == 75 ? 76 : 75 ))
    say "$kind $num start (domain $dom)"
    if [ "$kind" = h4 ]; then bash "$KIT/run_h4_ca.sh" "$num" "$dom"; rc=$?
    else bash "$KIT/run_ca.sh" "$kind" "$num" "$dom"; rc=$?; fi
    say "$kind $num rc=$rc $(tail -c 300 "$out/judge.txt" 2>/dev/null | tr '\n' ' ')"
    if grep -qE "MEMSTOP|stop at the .* limit|wall limit" "$out/run_meta.txt" 2>/dev/null; then
      SAFETY_FAILS=$((SAFETY_FAILS + 1)); say "$kind $num safety failure $SAFETY_FAILS: $(grep -E 'MEMSTOP|limit' "$out/run_meta.txt" | head -1)"
      [ $SAFETY_FAILS -lt 2 ] || { say "safety failure twice in this batch: batch stops"; return 1; }
    fi
    if [ "$rc" = 0 ] || [ "$rc" = 4 ] || [ "$rc" = 5 ]; then
      case $(amcl_state "$out") in
        differ) tool_fail "$kind $num AMCL z_hit or z_rand differ from the real config" || return 1
                move_aside "$out" fail; continue ;;
        unread) [ "$rc" = 5 ] || { rc=5; say "$kind $num AMCL values not read in the run: counted invalid"; } ;;
      esac
      v=$(judge_field "$out" verdict); m=$(judge_field "$out" mode)
      if [ "$v" = tool_error ]; then
        tool_fail "$kind $num judge tool_error" || return 1
        move_aside "$out" fail; continue
      fi
      if [ "$kind" != h4 ] && [ "$m" != skip ]; then
        tool_fail "$kind $num judged in mode $m, not skip" || return 1
        move_aside "$out" fail; continue
      fi
    fi
    case $rc in
      0|4) return 0 ;;
      5) invalid_tries=$((invalid_tries + 1))
         if [ $invalid_tries -ge 2 ]; then say "$kind $num invalid twice in a row: batch stops"; return 1; fi
         move_aside "$out" inv ;;
      *) tool_fail "$kind $num runner exit $rc (setup, precheck, lock or usage)" || return 1
         [ -e "$out" ] && move_aside "$out" fail ;;
    esac
  done
}
for n in 1 2; do
  for s in s1b s2; do run_one "$s" "$n" || exit 1; done
done
run_one s3 1 || exit 1
run_one h4 1 || exit 1
say "batch done (tool failures $TOOL_FAILS, safety failures $SAFETY_FAILS)"
