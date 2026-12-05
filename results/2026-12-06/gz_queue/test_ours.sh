#!/usr/bin/env bash
F=$(cd "$(dirname "$0")" && pwd)/gz_queue.sh
DOM=86; export ROS_DOMAIN_ID=86; Q=$(mktemp -d)
eval "$(sed -n '/^ancestors() {/,/^}/p;/^ours() {/,/^}/p;/^leftovers() {/,/^}/p' "$F")"
ROS_DOMAIN_ID=86 python3 -c 'import time; time.sleep(60)' & a=$!
ROS_DOMAIN_ID=85 python3 -c 'import time; time.sleep(60)' & b=$!
sleep 1
o=$(ours); echo "ours=[$o] a=$a b=$b"
case " $o " in *" $a "*) echo "PASS finds domain-86 python";; *) echo "FAIL";; esac
case " $o " in *" $b "*) echo "FAIL kills domain 85";; *) echo "PASS skips domain 85";; esac
case " $o " in *" $$ "*) echo "FAIL includes self";; *) echo "PASS skips self";; esac
# leftovers: 30 s 기다린 뒤 INT로 죽인다(파이썬 sleep은 INT에 죽음)
t0=$(date +%s); leftovers; echo "leftovers rc=$? after $(( $(date +%s) - t0 )) s"; kill -0 $a 2>/dev/null && echo "FAIL a alive" || echo "PASS a gone"; kill -0 $b 2>/dev/null && echo "PASS b alive" || echo "FAIL b gone"
kill $b 2>/dev/null; ls $Q
