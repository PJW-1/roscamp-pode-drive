# 2.6 단독 도착 시간 같은 부하 재측정: V0(병합 전 main 설치본) · V2(병합본 + follow_watch_s 1.0) 5판씩 번갈아 6묶음.
source /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh
W=/mnt/c/Users/pjw/ros2camp/wt/n4-fpcr; R=/mnt/c/Users/pjw/ros2camp/wt/n4-mainref
BR=$HOME/gg_build/n4_mainref; BM=$HOME/gg_build/n4_fpcr; OUT=$HOME/gz_runs/n4_fpcr26
mkdir -p $BR $OUT && cd $BR
MAKEFLAGS=-j6 nice -n 5 colcon build --base-paths $R --build-base $BR/build --install-base $BR/install \
  --packages-up-to pode_fsm pode_nav_config --packages-skip pode_rl_controller pode_compute_bench > $OUT/build_mainref.log 2>&1
echo "mainref build rc=$? $(tail -1 $OUT/build_mainref.log)"
cp $W/results/2026-12-03/fpcr_bench/v2_fsm.yaml $OUT/v2_fsm.yaml; cat $OUT/v2_fsm.yaml
cd $W; export FPCR_DOMAIN=68 FPCR_N_SINGLE=5
v0() { FPCR_INSTALL=$BR/install tools/fpcr_bench/run.sh $OUT/V0s_$1 V0 single 5 > $OUT/V0s_$1.out 2>&1; echo "V0 blk $1 rc=$? load $(cut -d' ' -f1 /proc/loadavg) $(date +%T)" | tee -a $OUT/order.txt; }
v2() { FPCR_INSTALL=$BM/install tools/fpcr_bench/run.sh $OUT/V2s_$1 V2 single 5 $OUT/v2_fsm.yaml > $OUT/V2s_$1.out 2>&1; echo "V2 blk $1 rc=$? load $(cut -d' ' -f1 /proc/loadavg) $(date +%T)" | tee -a $OUT/order.txt; }
for b in 1 2 3 4 5 6; do if [ $((b % 2)) = 1 ]; then v0 $b; v2 $b; else v2 $b; v0 $b; fi; done
python3 tools/fpcr_bench/analyze.py $OUT/V0s_? $OUT/V2s_? --out $OUT/summary_same_load > $OUT/analyze.out 2>&1; echo "analyze rc=$?"
ls $OUT/summary_same_load; cat $OUT/summary_same_load/compare_V0_V2.json 2>/dev/null | head -40
