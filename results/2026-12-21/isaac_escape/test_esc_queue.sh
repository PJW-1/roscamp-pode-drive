#!/bin/bash
# esc_queue.sh 시험(Isaac 없이, 가짜 python). 사용: bash results/2026-12-21/isaac_escape/test_esc_queue.sh
Q=$(cd "$(dirname "$0")" && pwd)/esc_queue.sh
T=$(mktemp -d)
trap 'rm -rf "$T"' EXIT
mkdir -p "$T/src/learning/store_arena" && echo aaaaaaaaaaaa > "$T/src/SOURCE_SHA"
cat > "$T/fakepy" <<'PY'
#!/bin/bash
# 가짜 python: --out 폴더에 결과를 만든다. 폴더 이름이 FAKE_FAIL이면 실패하고, FAKE_NOWRITE이면 쓰지 않고 성공한다
out=; prev=
for a in "$@"; do [ "$prev" = --out ] && out=$a; prev=$a; done
echo "$out" >> "$CALLS"
[ "$(basename "$out")" = "${FAKE_FAIL:-}" ] && exit 1
[ "$(basename "$out")" = "${FAKE_NOWRITE:-}" ] && exit 0
mkdir -p "$out"
case "$1" in *train.py) touch "$out/model_19.pt" ;; *) echo '{}' > "$out/eval.json" ;; esac
PY
chmod +x "$T/fakepy"
export PY=$T/fakepy R=$T/r CALLS=$T/calls P=$T/p1.pt
fail=0
check() { if eval "$2"; then echo "PASS $1"; else echo "FAIL $1"; fail=1; fi; }
q() { bash "$Q" "$T/src" "$@" > "$T/out.log" 2>&1; }

q nonsense; rc=$?
check "an unknown stage is refused before anything is written (rc $rc)" '[ $rc = 2 ] && [ ! -e "$R" ]'
FAKE_FAIL=e_old_held q base; rc=$?
check "a failed step makes the stage fail (rc $rc)" '[ $rc = 1 ]'
check "the other step still ran" '[ -f "$R/e_rule_held/eval.json" ]'
: > "$CALLS"; q base; rc=$?
check "rerun runs only the failed step (rc $rc, calls $(wc -l < "$CALLS"))" '[ $rc = 0 ] && [ "$(wc -l < "$CALLS")" = 1 ]'
: > "$CALLS"; rm -f "$R/e_rule_held/eval.json"; q base
check "a deleted result is run again" 'grep -q e_rule_held "$CALLS" && ! grep -q e_old_held "$CALLS"'
: > "$CALLS"; P=$T/p2.pt q base
check "another checkpoint is not skipped" '[ "$(wc -l < "$CALLS")" = 2 ]'
: > "$CALLS"; q base
check "back to the first checkpoint after the second overwrote the results: run again" '[ "$(wc -l < "$CALLS")" = 2 ]'
: > "$CALLS"; P=$T/p3.pt FAKE_NOWRITE=e_old_held q base; rc=$?
check "exit 0 without a new result file is a failure (rc $rc)" '[ $rc = 1 ] && [ ! -f "$R/e_old_held/.done" ]'
: > "$CALLS"; q base
check "a failed rerun is not skipped later" 'grep -q e_old_held "$CALLS"'
FAKE_FAIL=t_esc_E1_s1 q train E1; rc=$?
check "a failed training seed fails the stage and skips its evaluation (rc $rc)" '[ $rc = 1 ] && [ ! -d "$R/e_E1_s1_held" ] && [ -f "$R/e_E1_s2_held/eval.json" ]'
echo bbbbbbbbbbbb > "$T/src/SOURCE_SHA"; : > "$CALLS"; q base; rc=$?
check "another source copy in the same R is refused (rc $rc)" '[ $rc = 2 ] && [ ! -s "$CALLS" ]'
mkdir -p "$T/r2/t_esc_E1_s1" && touch "$T/r2/t_esc_E1_s1/model_5.pt"; : > "$CALLS"; R=$T/r2 q base; rc=$?
check "a non-empty R without SOURCE_SHA (interrupted older run) is refused (rc $rc)" '[ $rc = 2 ] && [ ! -s "$CALLS" ]'
exit $fail
