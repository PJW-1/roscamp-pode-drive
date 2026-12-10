#!/usr/bin/env bash
# 실행서 1.2절의 pode_ps · pode_down을 문서에서 그대로 뽑아 가짜 ssh로 돌린다(약 45 s)
#   bash tools/test/test_pode_down.sh [실행서 경로]
set -u
RBD=$(readlink -f "${1:-$(dirname "$0")/../../docs/real_runbook_2026-12-10.md}")
D=$(mktemp -d); trap 'rm -rf "$D"' EXIT; mkdir "$D/bin"
# 가짜 ssh: SCEN대로 stack_check stop/check 출력과 끝 코드를 낸다. 부른 횟수는 $STATE/n_<mode>
cat > "$D/bin/ssh" <<'FAKE'
#!/usr/bin/env bash
cat > /dev/null
mode=${@: -1}; n=$(( $(cat $STATE/n_$mode 2> /dev/null || echo 0) + 1 )); echo $n > $STATE/n_$mode
left() { echo "!!! pid 파일: 2887 그룹이 살아 있는데 우리 launch가 아니다(옛 pid 파일이거나 launch만 죽고 자식이 남음). 아래 목록을 본다"; echo "판정: 우리 스택 없음, 그 밖의 ROS 프로세스 있음(사람이 보고 정한다)"; exit 3; }
clean() { echo "판정: 스택 없음"; exit 0; }
case "$SCEN:$mode" in
  late:stop) left ;; late:check) [ $n -ge 3 ] && clean || left ;;
  stuck:*) left ;;
  team:stop) echo "판정: 우리 스택 없음, 그 밖의 ROS 프로세스 있음(사람이 보고 정한다)"; exit 3 ;;
  ok:stop) clean ;;
  run1:stop) echo "판정: 스택 돎"; exit 1 ;; run1:check) clean ;;
  sshfail:*) exit 255 ;;
  lineFail:stop) echo "!!! pid 파일: 2887 그룹이 살아 있는데 우리 launch가 아니다"; exit 255 ;;
  slow:stop) left ;; slow:check) [ $n -ge 9 ] && { sleep 60; clean; } || left ;;
esac
echo "unexpected $SCEN:$mode"; exit 9
FAKE
chmod +x "$D/bin/ssh"
export PATH=$D/bin:$PATH RB=$(dirname "$(dirname "$RBD")")
eval "$(awk '/^pode_ps\(\)/{print} /^pode_down\(\)/{f=1} f{print} f&&/^}/{f=0} /^pode_down\(\) \{.*\}$/{f=0}' "$RBD")"
fail=0
t() {  # t <시나리오> <기대 끝 코드> <기대 check 횟수 최소> <최대> <최소 s> <최대 s>
  export SCEN=$1 STATE=$D/$1; mkdir "$STATE"; local t0=$SECONDS rc n dt
  pode_down pinky@x > "$STATE/out" 2>&1; rc=$?; dt=$((SECONDS - t0)); n=$(cat "$STATE/n_check" 2> /dev/null || echo 0)
  if [ $rc = $2 ] && [ $n -ge $3 ] && [ $n -le $4 ] && [ $dt -ge $5 ] && [ $dt -le $6 ]; then echo "PASS $1 rc=$rc check=$n ${dt}s"
  else echo "FAIL $1 rc=$rc(기대 $2) check=$n(기대 $3~$4) ${dt}s(기대 $5~$6)"; sed 's/^/    /' "$STATE/out" | tail -4; fail=1; fi
}
t ok 0 0 0 0 1          # 바로 스택 없음: 다시 보지 않는다
t team 3 0 0 0 1        # 팀원 프로세스만(우리 그룹 아님): 기다리지 않고 실패
t sshfail 255 0 0 0 1   # ssh 실패: 기다리지 않는다
t run1 0 1 1 2 5        # 스택 돎(끝 코드 1) 뒤 정리됨
t late 0 3 3 8 12       # 12-10 실물: pid 파일 그룹에 joint_state_publisher가 늦게 남았다가 끝남
t lineFail 255 0 0 0 1  # 줄을 찍은 뒤 ssh 실패(255): 기다리지 않는다
t stuck 3 9 9 29 32     # 30 s 넘게 남음: 그 끝 코드로 실패(마지막 조회는 27 s 무렵)
t slow 124 9 9 29 33    # 마지막 조회가 응답 없음: 30 s 무렵 시간 제한으로 실패(늦은 0을 받지 않는다)
exit $fail
