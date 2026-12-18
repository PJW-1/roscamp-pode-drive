# J · K 분석 다시 돌리기: MSYS_NO_PATHCONV=1 wsl -e bash /mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_JK/run_all.sh
source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh; source $HOME/gg_build/real1217_1218/src/install/local_setup.bash
cd /mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad/r1218/an_JK
nice -n 19 python3 jbag.py box3_1 pode2 100 128 > j_b31_p2.txt 2>/dev/null
nice -n 19 python3 jbag.py box3_2 pode1 72 98 > j_b32_p1.txt 2>/dev/null
nice -n 19 python3 jgrid.py box3_1 pode2 118 > g_b31.txt 2>/dev/null
nice -n 19 python3 jgrid.py box3_2 pode1 89 > g_b32.txt 2>/dev/null
nice -n 19 python3 jstate.py box3_1 pode2 110 127 > st_b31.txt 2>/dev/null
nice -n 19 python3 jstate.py box3_2 pode1 80 97 > st_b32.txt 2>/dev/null
for r in run1 box3_1 box3_2 box3_3; do nice -n 19 python3 jstall.py $r > s_$r.txt 2>/dev/null; nice -n 19 python3 jpass.py $r > p_$r.txt 2>/dev/null; nice -n 19 python3 kall.py $r > kall_$r.txt 2>/dev/null; done
nice -n 19 python3 jclean.py box3_1 pode2 115 > c_b31.txt 2>/dev/null
nice -n 19 python3 jclean.py box3_2 pode1 86 > c_b32.txt 2>/dev/null
nice -n 19 python3 kbag.py run1 pode1 28.5 37 1.83 0.465 0 0.2 > k_run1_p1.txt 2>/dev/null
nice -n 19 python3 kbag.py box3_1 pode2 138.5 145.5 1.83 0.465 0 0.2 > k_b31_p2.txt 2>/dev/null
nice -n 19 python3 kbag.py box3_2 pode2 46 52 1.83 0.465 0 0.2 > k_b32_p2.txt 2>/dev/null
nice -n 19 python3 kbag.py box3_3 pode1 185.5 191 1.83 0.465 0 0.2 > k_b33_p1.txt 2>/dev/null
