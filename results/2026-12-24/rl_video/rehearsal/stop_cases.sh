#!/usr/bin/env bash
# run.sh stop이 두 연결의 성공 · 실패 · 지연 조합마다 맞게 알리는지 본다(로봇도 Gazebo도 안 쓴다)
source "$(dirname "$(readlink -f "$0")")/env.sh"; b=$RLV_TMP/stop_bin; mkdir -p "$b"; bad=0
cat > "$b/ssh" <<'X'
#!/usr/bin/env bash
case "$*" in *"-S none"*) k=$NEW;; *) k=$OLD;; esac
sleep "${k#*:}"; exit "${k%:*}"
X
chmod +x "$b/ssh"
while read -r old new want; do   # 끝 코드:걸린 초
  OLD=$old NEW=$new PATH=$b:$PATH RLV_DATA=$RLV_TMP/data "$RH/../scripts/run.sh" stop > /dev/null 2>&1; rc=$?
  [ $rc = "$want" ] && r=맞음 || { r=틀림; bad=1; }; echo "옛 연결 $old, 새 연결 $new → 끝 코드 $rc (바라는 값 $want) $r"
done <<'X'
0:0 0:0 0
255:0 0:0.02 0
255:0 0:1 0
0:0.1 255:3 0
0:3 255:0 0
255:0 255:0 1
X
exit $bad
