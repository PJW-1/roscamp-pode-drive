# hold 묶음(integ_1214b_hold)이 끝나기를 기다려 (1) 빠진 hold 판을 잇고 (2) 고친 predict 빌드(integ2)로 8판을 돌린다.
# 돌고 있는 스크립트는 고치지 않는다(12-14 06:14 사고: 돌던 판 스크립트를 고쳐 2판이 판정 전에 끝남)
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
while pgrep -f "[i]nteg_next.sh|[i]nteg_batch.sh" > /dev/null; do sleep 10; done
echo "hold batch gone $(date +%T)"; cat $HOME/gz_runs/r1214/integ_1214b_hold/batch.log
H=$HOME/gz_runs/r1214/integ_1214b_hold/h4
miss=""; for n in 1 2 3 4 5 6 7 8; do [ -e $H/${n}_on ] || { miss=$n; break; }; done
if [ -n "$miss" ]; then
  echo "hold: run $miss and after missing, resuming $(date +%T)"
  TAG=integ_1214b_hold START=$miss bash $S/integ_batch.sh
fi
export TAG=integ_1214c_predict CC=predict CA_INSTALL=$HOME/gg_build/r1214/integ2/src/install
bash $S/integ_r0.sh || exit 1
bash $S/integ_batch.sh
echo "all done $(date +%T)"
