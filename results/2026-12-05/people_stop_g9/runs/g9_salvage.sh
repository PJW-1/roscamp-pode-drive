# G9 판 기록 살리기(손 확인): kill -9로 metadata.yaml 없이 끝난 bag을 reindex한 뒤 판정 입력을 다시 만들고 판정한다. 판은 다시 돌리지 않는다.
source /mnt/c/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/env.sh
source $HOME/gg_build/w5_people/install/local_setup.bash
H=/mnt/c/Users/pjw/ros2camp/wt/w5-g9/results/2026-12-05/people_stop_g9
for n in 1 2 3; do
  R=$HOME/gz_runs/people_g9/run_$n
  [ -f $R/bag/metadata.yaml ] || nice -n 19 ros2 bag reindex $R/bag -s mcap > $R/reindex.out 2>&1
  echo "run_$n reindex rc=$? meta=$(ls $R/bag/metadata.yaml 2>/dev/null)"
  python3 $H/judge_g9.py --export $R > $R/export2.out 2>&1; echo "run_$n export rc=$?"; tail -2 $R/export2.out
done
python3 $H/judge_g9.py $HOME/gz_runs/people_g9/run_1 $HOME/gz_runs/people_g9/run_2 $HOME/gz_runs/people_g9/run_3 --out $HOME/gz_runs/people_g9/g9_salvage.json 2>&1 | tail -8
echo SALVAGE DONE
