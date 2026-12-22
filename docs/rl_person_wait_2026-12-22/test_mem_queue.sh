#!/usr/bin/env bash
# queue.sh mem_try, mem, mem_ppo with a fake python (no Isaac, a few seconds). Needs the frozen copy and pv21 on drive D.
# Use: bash test_mem_queue.sh <SRC>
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
  *train.py*) case "$*" in *im_s[12]/model_2642.pt*) touch "$out/model_2941.pt" ;; *) touch "$out/model_$((2342 + it)).pt" ;; esac ;;
  *play.py*) touch "$out/eval.json" ;;
  *widen_checkpoint.py*)  # like the real one: observation fields only
    case "$*" in *robot_max* | *mover_* | *near_wall*) exit 1 ;; esac
    echo "$2" > "$3" ;;
  *"judge.py pick") echo "{\"huber\": $PICK}" > "$4" ;;
  *"judge.py imit") echo "{\"candidates\": {\"ia\": {\"unseen_inside\": {\"memory_next\": $NEXT}}}, \"ppo_next\": true}" > "$5" ;;
esac
P
chmod +x "$T/py"
export PY=$T/py LOG=$T/log ROOT=$T/root NEXT=true PICK=0.05
bad=0
ok() { if eval "$2"; then echo "ok   $1"; else echo "FAIL $1"; bad=1; fi; }
run() { : > "$LOG"; bash "$Q" "$SRC" "$@" > "$T/out" 2>&1; }
trains() { grep "train.py" "$LOG"; }
R=$ROOT/runs
NEXT=false run mem_try; ok "stops when ia does not ask for the memory step" '[ $? = 2 ] && ! trains'
run mem im_s1; ok "no main run before the short runs chose the loss" '[ $? = 2 ] && ! trains'
run mem_try; ok "three short runs, one evaluation more" '[ $? = 0 ] && [ "$(trains | wc -l)" = 3 ] && [ "$(grep -c "play.py" "$LOG")" = 4 ]'
ok "new cells in training and evaluation of mem and memH, not of H and r0vp" \
  '[ "$(grep -cE "(train|play).py.*(/t_mem|/e_mem).*person_mem_obs=1" "$LOG")" = 4 ] && ! grep -E "(/t_H|/e_H|/e_r0vp)" "$LOG" | grep -q person_mem_obs'
run mem im_s1; ok "seed 1 with the chosen loss from its own start" 'trains | grep -q -- "--imitate_huber 0.05" && trains | grep -q "init_mem_s1.pt" && [ "$(grep -c "play.py.*person_mem_obs=1.*watch" "$LOG")" = 3 ]'
run mem 0 im_s2; ok "a loss on the command line is refused" '[ $? = 2 ] && ! trains'
run mem; ok "seed 2 with the same loss, seed 1 skipped" '[ "$(trains | wc -l)" = 1 ] && trains | grep -q -- "--imitate_huber 0.05" && trains | grep -q "init_mem_s2.pt"'
ok "the start checkpoint of seed 2 comes from r0vp seed 2" 'grep -q "t_r0vp_s2/model_2343.pt" "$R/init_mem_s2.pt"'
run mem_ppo; ok "PPO continues the memory runs with the new cells" '[ "$(trains | grep -c "t_im_s[12]/model_2642.pt.*symmetry aug.*person_mem_obs=1")" = 2 ]'
exit $bad
