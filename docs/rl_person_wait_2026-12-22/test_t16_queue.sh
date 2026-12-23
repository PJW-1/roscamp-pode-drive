#!/usr/bin/env bash
# queue.sh teach16, imit16_smoke, imit16 with a fake python (no Isaac, a few seconds). Needs the frozen copy and pv21 on drive D.
# Use: bash test_t16_queue.sh <SRC>
set -u
SRC=${1:?frozen copy}
Q=$(cd "$(dirname "$0")" && pwd)/queue.sh
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
cat > "$T/py" <<'P'
#!/usr/bin/env bash
echo "$*" >> "$LOG"
out= it= prev=
for a in "$@"; do case "$prev" in --out) out=$a ;; --max_iterations) it=$a ;; esac; prev=$a; done
case "$1 ${2:-}" in
  -c*) shift; exec python -c "$@" ;;
  *train.py*) touch "$out/model_$((2342 + it)).pt" ;;
  *play.py*) touch "$out/eval.json" ;;
  *"judge.py imit") echo "{\"complete\": true, \"candidates\": {\"$7\": {\"pass\": $PASS}}}" > "$5" ;;
  *band_seen.py*) echo "{}" > "$2"; exit "$SEEN" ;;
esac
P
chmod +x "$T/py"
export PY=$T/py LOG=$T/log PASS=true SEEN=0
bad=0
ok() { if eval "$2"; then echo "ok   $1"; else echo "FAIL $1"; bad=1; fi; }
run() { : > "$LOG"; bash "$Q" "$SRC" "$@" > "$T/out" 2>&1; }
trains() { grep "train.py" "$LOG"; }
TEACH=rest_s=0.5,stop_m=0.16,blind_m=0.08
for why in rule seen; do
  export ROOT=$T/$why
  if [ $why = rule ]; then PASS=false SEEN=0 run teach16; else PASS=true SEEN=1 run teach16; fi
  ok "a teacher that fails ($why) is not followed" '[ $? = 1 ] && [ ! -f "$ROOT/runs/teach16_ok" ]'
  run imit16_smoke; ok "  no small check" '[ $? = 2 ] && ! trains'
  run imit16; ok "  no training" '[ $? = 2 ] && ! trains'
done
export ROOT=$T/good
run teach16; ok "the teacher passes" '[ $? = 0 ] && [ -f "$ROOT/runs/teach16_ok" ]'
ok "six evaluations of r0vp with the rule at 16 cm" \
  '[ "$(grep -cE "play.py.*t_r0vp_s[12]/model_2343.pt.*--person_band true,$TEACH --track 256" "$LOG")" = 6 ] && ! trains'
run imit16 ib_s1; ok "no training before the small check" '[ $? = 2 ] && ! trains'
cp "$ROOT/runs/teach16_ok" "$T/keep"; echo another > "$ROOT/runs/teach16_ok"
run imit16_smoke; ok "a teacher passed by another source copy does not count" '[ $? = 2 ] && ! trains'
cp "$T/keep" "$ROOT/runs/teach16_ok"
mkdir -p "$ROOT/smoke_$(cut -c1-12 "$SRC/SOURCE_SHA")"; touch "$ROOT/smoke_$(cut -c1-12 "$SRC/SOURCE_SHA")/ok"
run imit16 ib_s1; ok "the small check of the old teacher does not count" '[ $? = 2 ] && ! trains'
run imit16_smoke; ok "the small check follows the same teacher" '[ $? = 0 ] && trains | grep -q -- "--imitate_band $TEACH "'
run imit16 ib_s1; ok "seed 1 from r0vp seed 1 with that teacher, squared error, old cells" \
  '[ $? = 0 ] && [ "$(trains | wc -l)" = 1 ] && trains | grep -q "t_r0vp_s1/model_2343.pt --imitate_band $TEACH " && ! trains | grep -qE "huber|person_mem"'
ok "condition 5 is recorded for the policy" 'grep -q "band_seen.py.*e_ib_s1_xcross" "$LOG"'
ok "three evaluations that only watch" '[ "$(grep -cE "play.py.*--person_band watch,$TEACH --track 256" "$LOG")" = 3 ]'
run imit16; ok "then seed 2 only" '[ "$(trains | wc -l)" = 1 ] && trains | grep -q "t_r0vp_s2/model_2343.pt"'
export ROOT=$T/old
run teach; ok "the old teacher stage is unchanged" '[ "$(grep -cE -- "--person_band true,rest_s=0.5$" "$LOG")" = 6 ]'
exit $bad
