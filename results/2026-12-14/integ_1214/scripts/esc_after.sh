# predict 묶음(integ_after.sh)이 끝나면 탈출 판 4개(장애물 없음)를 integ3 빌드(232a9b83a)로 돌린다
S=/mnt/c/Users/pjw/AppData/Local/Temp/claude/s/347330648408/scratchpad
while pgrep -f "[i]nteg_after.sh|[i]nteg_batch.sh" > /dev/null; do sleep 10; done
echo "predict batch gone $(date +%T)"
export TAG=integ_1214d_escape CA_INSTALL=$HOME/gg_build/r1214/integ3/src/install
export ESC_PATH='[[1.675, 0.3375], [1.677, 0.47], [1.60, 0.5375], [1.45, 0.5375]]'
bash $S/esc_r0.sh || exit 1
bash $S/esc_batch.sh
echo "escape done $(date +%T)"
