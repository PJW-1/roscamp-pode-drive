#!/bin/bash
# 기본 띠 "건너뛰기 모드" 판정 묶음(사용자 12-13 18:30 지시 A2 · A3, 기준 ../clean_avoid_skip/README.md 1절):
# s1b 1, s2 1, s1b 2, s2 2, s3 1, H4 1. clean_avoid 켬, clean_avoid_detour_half_m은 설치본 기본(0 -> 0.185) 그대로.
# 길 검사 모드(path, 사용자 12-13 18:30 지시 B3, 기준 ../clean_avoid_path/README.md): clean_avoid_path_check도 켜고
#   (CA_PATH_CHECK=1), 판정 모드 path로 s1b 1 ~ 3, s2 1 ~ 3, s3 1, H4 1을 돈다.
# 가장자리 틈 고침 모드(edge, 사용자 12-14 지시, 기준 ../../2026-12-14/clean_edge_gap/README.md): 관제 사본에
#   clean_edge_gap_m 0.045(CA_EDGE_GAP)를 더하고, 판정 모드 edge로 물체 없는 e0 1 ~ 5, H4 1을 돈다(H4도 판정 모드를 본다).
#   빌드 설치본에는 clean_edge_gap_m 키가 기본 0으로 있어야 한다.
# 사용: bash run_skip_batch.sh <빌드 이름> <바퀴 real|disc> [skip|path|edge(기본 skip)]
#   빌드는 ~/gg_build/rs1210/<이름>/src(git archive로 푼 고정 사본, install 포함). 판 도구도 그 사본 안의 것을 쓴다.
#   판 폴더 ~/gz_runs/<빌드 이름>, 묶음 기록 ~/gz_runs/<빌드 이름>_batch.log. 실행기가 판마다 무거운 작업 잠금을 쥐고 놓는다.
# 멈춤(사용자 12-13 18:30: "멈추는 경우는 같은 도구 · 안전 실패가 두 번일 때뿐"): 실패를 종류별로 센다. 같은 종류가 묶음에서
#   두 번째면 멈춘다. 첫 번째면 그 판 폴더를 옮기고(<판>_failN · <판>_invN) 같은 판을 다시 돈다. 종류:
#   도구: tool:judge_error(판정기 tool_error), tool:mode(청소 장면 판정 모드가 이 묶음 모드가 아님), tool:switch(판 파라미터
#     사본의 clean_avoid_path_check가 이 묶음 모드와 다름), tool:amcl_differ(z_hit · z_rand가
#     실물 값과 다름), 실행기 끝 코드 1 · 2는 run_meta.txt 까닭 줄로 나눈다(tool:precheck, tool:params, tool:setup_<첫 낱말>,
#     tool:runner_rc<끝 코드>: 잠금 · 사용법처럼 까닭 줄이 없는 것)
#   측정(무효 판, 끝 코드 5. 판을 잴 수 없었던 도구 실패로 센다): tool:invalid_rtf, tool:invalid_end, tool:invalid_pose,
#     tool:invalid_amcl_unread, tool:invalid_undetermined, tool:invalid_other
#   안전: safety:memstop, safety:wall_limit(run_meta.txt). 이 판은 판정과 상관없이 무효로 다룬다
#   예외 하나: 묶음 시작 전 설치본 확인(기능 수치 · 시뮬 AMCL 기본)이 틀리면 바로 멈춘다(다시 해도 같은 결과, 판을 돌 수 없음).
#   불합격(4)은 적고 다음 판으로 간다.
set -u
NAME=${1:?build name}
WHEEL=${2:?wheel real or disc}
MODE=${3:-skip}
case $WHEEL in real|disc) ;; *) echo "wheel must be real or disc, got $WHEEL"; exit 2 ;; esac
case $MODE in skip|path|edge) ;; *) echo "mode must be skip, path or edge, got $MODE"; exit 2 ;; esac
EDGE_GAP=0.045  # edge 모드의 판 값(사용자 12-14: 방법 3, 가장자리 틈 0.045 m)
SRC=$HOME/gg_build/rs1210/$NAME/src
KIT=$SRC/results/2026-12-13/clean_avoid
export CA_INSTALL=$SRC/install CA_RUNS=$HOME/gz_runs/$NAME CA_JUDGE_MODE=$MODE CA_WHEEL=$WHEEL
unset CA_GUI CA_DETOUR_HALF CA_PATH_CHECK CA_EDGE_GAP
[ "$MODE" = path ] && export CA_PATH_CHECK=1
[ "$MODE" = edge ] && export CA_EDGE_GAP=$EDGE_GAP
LOG=$HOME/gz_runs/${NAME}_batch.log
declare -A FAILS=()
mkdir -p "$CA_RUNS"
say() { echo "$(date -Is) $*" | tee -a "$LOG"; }
[ -f "$CA_INSTALL/setup.bash" ] || { say "no install $CA_INSTALL"; exit 1; }
# 판 전 기준(README 1.1)의 기능 수치가 설치본 기본값과 같은지 본다(사본은 네 키만 바꾼다). (가)의 키는 없어야 한다
PARAMS=$(bash -c 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; source "$1/setup.bash" >/dev/null 2>&1
  python3 -c "import fleet_core.common.params as p; print(p.DEFAULT_PARAMS)"' _ "$CA_INSTALL")
python3 - "$PARAMS" "$MODE" <<'PY' || { say "installed feature numbers differ from README 1.1: batch stops"; exit 1; }
import sys, yaml
d = yaml.safe_load(open(sys.argv[1], encoding="utf-8"))
want = {"clean_avoid": False, "clean_avoid_look_m": 0.20, "clean_avoid_margin_m": 0.03,
        "clean_avoid_map_age_s": 3.0, "footprint_radius_m": 0.085,
        "clean_avoid_costmap_topic": "/{robot}/global_costmap/costmap", "clean_avoid_detour_half_m": 0.0,
        "clean_detour_margin_m": 0.20}
if sys.argv[2] == "path":  # 길 검사 키는 설치본 기본(끔, 여유 0.03, 상한 2.0 s)이어야 하고 사본이 스위치만 켠다
    want.update({"clean_avoid_path_check": False, "clean_avoid_path_margin_m": 0.03,
                 "clean_avoid_path_timeout_s": 2.0, "clean_avoid_path_action": "/{robot}/compute_path_to_pose"})
if sys.argv[2] == "edge":  # 가장자리 틈 키는 설치본 기본(0 = coverage 3 cm)이어야 하고 사본이 0.045로 바꾼다
    want["clean_edge_gap_m"] = 0
bad = {k: d.get(k) for k, v in want.items() if d.get(k) != v}
if sys.argv[2] in ("skip", "edge") and d.get("clean_avoid_path_check", False) is not False:
    bad["clean_avoid_path_check"] = d.get("clean_avoid_path_check")
if "clean_stuck_on_refusal" in d:
    bad["clean_stuck_on_refusal"] = "present (the silent-stop part must not be in this build)"
print("feature numbers", "ok" if not bad else f"differ {bad}", sys.argv[1])
sys.exit(1 if bad else 0)
PY
AM=$(bash -c 'source /opt/ros/jazzy/setup.bash >/dev/null 2>&1; source "$1/setup.bash" >/dev/null 2>&1
  python3 -c "import fleet_gz_sim.launch_parts as l; m = l.sim_amcl_of(\"\"); print(m, l.SIM_AMCL_VALUES[m])"' _ "$CA_INSTALL" 2>&1)
[ "$AM" = "real {}" ] || { say "installed sim AMCL default is not real with no override ($AM): batch stops"; exit 1; }
say "installed sim AMCL default: $AM"
say "batch start build=$NAME sha=$(cat "$HOME/gg_build/rs1210/$NAME/SHA" 2>/dev/null) kit=$KIT wheel=$WHEEL judge_mode=$CA_JUDGE_MODE path_check=${CA_PATH_CHECK:-0}"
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
move_aside() {  # $1 판 폴더, $2 꼬리(inv · fail · stale)
  local k=1; while [ -e "${1}_$2$k" ]; do k=$((k + 1)); done
  mv "$1" "${1}_$2$k" && say "moved to ${1}_$2$k"
}
fail_kind() {  # $1 종류, $2 까닭. 같은 종류가 두 번째면 1(멈춤)
  FAILS[$1]=$(( ${FAILS[$1]:-0} + 1 )); say "failure $1 (${FAILS[$1]} in this batch): $2"
  [ "${FAILS[$1]}" -lt 2 ] || { say "the same failure $1 twice in this batch: batch stops"; return 1; }
}
invalid_kind() {  # $1 판 폴더 -> 무효 까닭 종류
  python3 - "$1/judge.json" <<'PY'
import json, sys
try:
    d = json.load(open(sys.argv[1], encoding="utf-8"))
except Exception:
    print("tool:invalid_other"); sys.exit()
w = " ".join(d.get("why") or [])
v = d.get("verdict")
kind = ("tool:invalid_rtf" if "RTF" in w or "real-time factor" in w else "tool:invalid_end" if "did not end" in w
        else "tool:invalid_pose" if "pose not recorded" in w else "tool:invalid_undetermined" if v == "undetermined"
        else "tool:invalid_other")
print(kind)
PY
}
safety_of() {  # $1 판 폴더 -> safety:memstop · safety:wall_limit · 빈 줄
  if grep -q "MEMSTOP" "$1/run_meta.txt" 2>/dev/null; then echo safety:memstop
  elif grep -qE "stop at the .* limit|wall limit" "$1/run_meta.txt" 2>/dev/null; then echo safety:wall_limit
  else echo ""; fi
}
runner_kind() {  # $1 판 폴더, $2 끝 코드 -> 실행기 실패 종류(run_meta.txt 까닭 줄)
  local m=$1/run_meta.txt
  if grep -q "AMCL differ" "$m" 2>/dev/null; then echo tool:amcl_differ
  elif grep -q "^setup failed: precheck" "$m" 2>/dev/null; then echo tool:precheck
  elif grep -q "^setup failed: params" "$m" 2>/dev/null; then echo tool:params
  elif grep -q "^setup failed: " "$m" 2>/dev/null; then echo "tool:setup_$(grep -m1 '^setup failed: ' "$m" | awk '{print $3}' | tr -cd 'A-Za-z0-9_')"
  else echo "tool:runner_rc$2"; fi
}
switch_ok() {  # $1 판 폴더, $2 종류 -> 판 관제 파라미터 사본의 clean_avoid_path_check · clean_edge_gap_m(YAML로 읽음)이
  # 이 묶음 모드와 맞는가(edge 모드: 가장자리 틈이 EDGE_GAP, 다른 모드: 키가 없거나 0)
  local pf=$1/fleet_params.yaml; [ "$2" = h4 ] && pf=$1/h4_fleet_params.yaml
  python3 - "$pf" "$MODE" "$EDGE_GAP" <<'PY'
import math, sys, yaml
try:
    d = yaml.safe_load(open(sys.argv[1], encoding="utf-8")) or {}
except Exception:
    sys.exit(1)
on, gap = d.get("clean_avoid_path_check", False), d.get("clean_edge_gap_m", 0)
if isinstance(gap, bool) or not isinstance(gap, (int, float)):
    sys.exit(1)
gap_ok = math.isclose(gap, float(sys.argv[3]), abs_tol=1e-9) if sys.argv[2] == "edge" else gap == 0
sys.exit(0 if (on is True) == (sys.argv[2] == "path") and gap_ok else 1)
PY
}
mode_ok() {  # $1 판 폴더, $2 종류 -> 판정 모드가 이 묶음 모드인가(H4 판정기는 edge 모드에서만 모드를 가린다)
  [ "$2" = h4 ] && [ "$MODE" != edge ] && return 0
  [ "$(judge_field "$1" mode)" = "$MODE" ]
}
settings_ok() {  # $1 판 폴더, $2 종류 -> 이 묶음 설정(바퀴, 판정 모드)으로 돈 판이고 안전 실패 표시가 없는가
  [ -z "$(safety_of "$1")" ] || return 1
  grep -q "wheel_shape:=$WHEEL" "$1/run_meta.txt" 2>/dev/null || return 1
  # 길 검사 모드면 그 판 관제 파라미터 사본에 스위치가 켜져 있어야 하고, 건너뛰기 모드면 켜져 있지 않아야 한다
  switch_ok "$1" "$2" || return 1
  mode_ok "$1" "$2"
}
run_one() {  # $1 종류(s1b|s2|s3|e0|h4) $2 번호
  local kind=$1 num=$2 out rc v m
  if [ "$kind" = h4 ]; then out=$CA_RUNS/h4/${num}_on; else out=$CA_RUNS/${kind}_$num; fi
  if [ -e "$out" ]; then
    v=$(judge_field "$out" verdict)
    if { [ "$v" = pass ] || [ "$v" = fail ]; } && [ "$(amcl_state "$out")" = match ] && settings_ok "$out" "$kind"; then
      say "$kind $num already judged ($v) with wheel $WHEEL and this judge mode, skip"; return 0
    fi
    say "$kind $num folder exists (verdict $v) but not judged with this batch's settings: moved aside, run again"
    move_aside "$out" stale
  fi
  while :; do
    dom=$(( dom == 75 ? 76 : 75 ))
    say "$kind $num start (domain $dom)"
    if [ "$kind" = h4 ]; then bash "$KIT/run_h4_ca.sh" "$num" "$dom"; rc=$?
    else bash "$KIT/run_ca.sh" "$kind" "$num" "$dom"; rc=$?; fi
    say "$kind $num rc=$rc $(tail -c 300 "$out/judge.txt" 2>/dev/null | tr '\n' ' ')"
    # 안전 실패: 판정과 상관없이 무효로 다룬다(H4 판정기는 벽시계 상한을 보지 않는다)
    local safety; safety=$(safety_of "$out")
    if [ -n "$safety" ]; then
      fail_kind "$safety" "$kind $num $(grep -E 'MEMSTOP|limit' "$out/run_meta.txt" | head -1)" || return 1
      move_aside "$out" inv; continue
    fi
    if [ "$rc" = 0 ] || [ "$rc" = 4 ] || [ "$rc" = 5 ]; then
      case $(amcl_state "$out") in
        differ) fail_kind tool:amcl_differ "$kind $num AMCL z_hit or z_rand differ from the real config" || return 1
                move_aside "$out" fail; continue ;;
        unread) if [ "$rc" != 5 ]; then rc=5; say "$kind $num AMCL values not read in the run: counted invalid"; fi
                fail_kind tool:invalid_amcl_unread "$kind $num" || return 1
                move_aside "$out" inv; continue ;;
      esac
      v=$(judge_field "$out" verdict); m=$(judge_field "$out" mode)
      if [ "$v" = tool_error ]; then
        fail_kind tool:judge_error "$kind $num $(judge_field "$out" why)" || return 1
        move_aside "$out" fail; continue
      fi
      # 판을 돈 실행기 · 장면 도구는 빌드 사본의 것이다. 사본이 CA_PATH_CHECK를 모르는 옛 도구면 스위치가 꺼진 채 돈다
      if ! switch_ok "$out" "$kind"; then
        fail_kind tool:switch "$kind $num param copy clean_avoid_path_check or clean_edge_gap_m does not match mode $MODE" || return 1
        move_aside "$out" fail; continue
      fi
      if ! mode_ok "$out" "$kind"; then
        fail_kind tool:mode "$kind $num judged in mode $m, not $MODE" || return 1
        move_aside "$out" fail; continue
      fi
    fi
    case $rc in
      0|4) return 0 ;;
      5) fail_kind "$(invalid_kind "$out")" "$kind $num $(judge_field "$out" why)" || return 1
         move_aside "$out" inv ;;
      *) fail_kind "$(runner_kind "$out" "$rc")" "$kind $num runner exit $rc $(grep -m1 -E '^setup failed|AMCL differ' "$out/run_meta.txt" 2>/dev/null)" || return 1
         [ -e "$out" ] && move_aside "$out" fail ;;
    esac
  done
}
if [ "$MODE" = edge ]; then
  for n in 1 2 3 4 5; do run_one e0 "$n" || exit 1; done
else
  NUMS="1 2"; [ "$MODE" = path ] && NUMS="1 2 3"
  for n in $NUMS; do
    for s in s1b s2; do run_one "$s" "$n" || exit 1; done
  done
  run_one s3 1 || exit 1
fi
run_one h4 1 || exit 1
say "batch done (failures by kind: $(for k in "${!FAILS[@]}"; do printf '%s=%s ' "$k" "${FAILS[$k]}"; done))"
