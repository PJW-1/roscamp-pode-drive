#!/usr/bin/env bash
# 12-14 통합 판 8개(사용자 05:0x 지시 "한 4판, 장애물 카트 크기 하나 두고 4판"): 1 ~ 4 장애물 없음, 5 ~ 8 카트(s2).
# 판정은 H4 판정기 그대로(fh4_judge.py run). 한 판씩, 판마다 칸 1 잠금을 쥐고 놓는다. 무효 판은 같은 번호를 세 번까지.
# 사용: TAG=<판 뿌리 이름> bash integ_batch.sh   (CA_INSTALL · FH4_EXTRA는 밖에서 줄 수 있음)
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
export CA_INSTALL=${CA_INSTALL:-$HOME/gg_build/r1214/integ/src/install} CA_WHEEL=real W6_ENV=$S/integ_env.sh
export CA_RUNS=$HOME/gz_runs/r1214/${TAG:?TAG}
export FH4_PARAMS=$CA_RUNS/r0/fleet_params_integ.yaml FH4_WANT=$CA_RUNS/r0/params_check.json
export FH4_GOAL=FollowPathMPPI_G_settle_A3_e_f_g FH4_CLEAN_AVOID=on FH4_EXTRA=${FH4_EXTRA-keepout_from_fleet:=true}
[ -s "$FH4_PARAMS" ] && [ -s "$FH4_WANT" ] || { echo "no params copy in $CA_RUNS/r0"; exit 1; }
LOG=$CA_RUNS/batch.log
one() {  # $1 번호, $2 장면
  for try in 1 2 3; do
    [ -e "$CA_RUNS/h4/${1}_on" ] && mv "$CA_RUNS/h4/${1}_on" "$CA_RUNS/h4/${1}_on.void$try"
    bash $S/run_fh4x.sh "$1" 89 $2; rc=$?
    echo "$(date '+%F %T') run $1 scene ${2:-none} try $try rc $rc" | tee -a "$LOG"
    [ "$rc" = 5 ] || [ "$rc" = 1 ] || return 0
  done
}
START=${START:-1}  # 이어 돌릴 때 시작 번호
for n in 1 2 3 4; do [ $n -ge $START ] && one $n; done
for n in 5 6 7 8; do [ $n -ge $START ] && one $n s2; done
echo "$(date '+%F %T') batch end" | tee -a "$LOG"
