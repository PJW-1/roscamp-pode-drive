# 목 12-10 학원 실물 실행서 (학원 PC에서 붙여 넣는 명령)

- 바탕: 12-07 실행서 `docs/real_week_runbook_2026-12-07.md`(브랜치 `docs/real-week-runbook-2026-12-07`, `b194fb0e`). 오늘 쓰는 절만 옮겨 고쳤고, 옛 실행서의 10.2 · 10.3절 빈 칸을 채웠다. 옛 절 번호는 제목 끝 괄호에 적었다.
- 이 문서는 12-10 새벽 집 PC에서 로봇을 만지지 않고 썼다. 새 스크립트 둘은 가짜 ps · 가짜 기록 시험과 저장소의 Gazebo G12 기록으로만 확인했다(10절). 배포는 **[사용자 확인]** 표시가 있는 줄에서만, 사용자가 말할 때 한다.
- 지금 상태(12-09 끝): 1 ~ 4단계 끝. 세 대 모두 `ab591b4f` 배포, CPU 줄이기 적용, `nav2_smac_planner` 있음. pode1에서는 팀원 bringup이 돌고 있었다. 디스커버리 서버는 학원 PC에서 11811로 띄웠다.
- 위치 · 주소는 12-07 실행서와 같다. 도메인 6, 디스커버리 서버 `192.168.0.252:11811`(`net.sh` 기본값).

| 로봇 | 주소 | 시작 자리(v7, 북쪽) | 시작 좌표 |
|---|---|---|---|
| pode2 | 192.168.0.201 | P-1 | 0.12 0.10 1.5708 |
| pode1 | 192.168.0.200 | P-2 | 0.38 0.10 1.5708 |
| pode3 | 192.168.0.202 | P-3 | 0.64 0.10 1.5708 |

## 0. 내일 아침 순서 (한 줄에 하나)

1. 작업 폴더 · 변수 준비(1.1), 함수 붙여 넣기(1.2), 디스커버리 서버 확인(1.3).
2. 세 대 상태 보기(1.4). pode1에 팀원 bringup이 있으면 팀원에게 꺼 달라고 부탁하고, 쓸 수 없으면 두 대 판으로 간다.
3. 5단계 G12 + G11 맞는 자리 3회: 세 대(3.2) 또는 pode2 + pode3(3.3).
4. G11 자리 바꿈 시험(4절, 옛 10.2).
5. FollowWall amcl 줄자 확인(5.1). 치우침이 모두 5 mm 이하일 때만 다음 줄로 간다.
6. **[사용자 확인]** pode2에 FollowWall 시험 브랜치 `d4974937` 배포(5.2).
7. FollowWall amcl 6판 ABBA, TAG `1209_fw_*`(5.3), 판정(5.4).
8. **[사용자 확인]** pode2를 main `ab591b4f`로 되돌림(5.5). 6번 배포를 했다면, 7번 판을 도중에 그만뒀어도 이 줄은 한다. 6번 배포 전에 멈췄다면 pode2는 main 그대로라 건너뛴다.
9. (조건이 차면) Lattice pode3 Pi 4 측정 · 짧은 주행(6절): **[사용자 확인]** pode3 배포. 지금은 조건이 차지 않아 건너뛴다.
10. (조건이 차면) 회전 안전 실물 확인(7절): **[사용자 확인]** 배포. 지금은 조건이 차지 않아 건너뛴다.
11. 하루 끝 확인(8절): 세 대 스택 없음, 로봇 소스 = `ab591b4f`.

- 3 · 4번(pode1 · pode3 쓰임)과 5 ~ 8번(pode2만 씀)은 서로 기다리지 않는다. pode1을 기다리는 동안 FollowWall을 먼저 해도 된다(9절 1번). 다만 FollowWall 판 동안 다른 로봇에 떠 있는 우리 스택은 내려 둔다. 팀원 bringup은 끄지 않고, 그 로봇을 어디에 둘지 사용자가 정한다(5절 준비, 9절 2번).

## 0.1 12-07 실행서에서 바뀐 것

1. **오래된 PID 결함 고침.** 옛 1.4절 상태 보기, `pode2_down`의 확인, 로봇의 `stop.sh`, FollowWall `up.sh`의 "이미 돈다" 검사는 모두 `logs/launch.pid`만 믿었다 [확정: `ab591b4f:tools/real_pode/stop.sh` 4 · 5줄은 pid 파일이 없거나 그 그룹이 없으면 "not running"을 찍고 끝 코드 0, 옛 실행서(`b194fb0e`) 143줄은 pid 파일 그룹이 없으면 "스택 없음", `d4974937` `up.sh` 16줄도 pid 파일 그룹만 본다]. 그래서 pid 파일이 지워졌거나 옛것이면, launch가 돌고 있어도 "내려감 · 스택 없음"으로 보이고 그 위에 스택을 또 띄울 수 있었다.
   - 고친 방법: 새 `tools/real_pode/stack_check.sh`를 ssh 표준 입력으로 보내(로봇에 두지 않는다) `ps`로 명령 줄에 `real_pode.launch.py`나 `pode_fsm.launch.py`가 있고 작업 폴더(`/proc/<pid>/cwd`)가 키트 폴더 `~/nav2fleet_real`인 프로세스의 **그룹**을 찾는다. bag 녹화기도 작업 폴더가 키트 폴더인 것만 우리 것이다(`bag_record.sh`와 같은 확인). `start.sh`가 `setsid`로 띄우므로 launch 프로세스가 그룹 우두머리다(`start.sh` 141 ~ 157줄).
   - `pode_ps`(보기)와 `pode_down`(내리기 + 확인)이 이 스크립트를 쓴다. 로봇의 `stop.sh`는 pid 파일 그룹의 명령 줄만 보므로, 그 그룹이 살아 있는데 키트 폴더의 우리 launch가 아니면 `pode_down`은 `stop.sh`를 부르지 않는다(`-- stop.sh 건너뜀`). `pode_down`은 `stop.sh` · `bag_record.sh stop` 뒤에도 남은 우리 그룹에 TERM, 남은 bag 녹화기에 INT를 보내고 다시 본다. 그 밖의 ROS 프로세스(팀원 bringup, launch만 죽고 남은 자식)는 목록만 보여 주고 끄지 않는다.
   - 띄우기 전(`pode_start`, `up.sh` 앞)에도 `pode_ps`가 끝 코드 0일 때만 띄운다.
2. **판정 스크립트.** 새 `tools/real_pode/start_judge.py`가 로봇 launch 기록 하나로 G12 · G11을 판정한다. 찾는 줄은 3.1절에 적었다.
3. **IDLE 기다림은 옛 실행서와 같은 약 60 s다.** `pode_wait_idle`이 걸린 시간을 찍도록 고쳤고, 제한 시간을 둘째 인자나 `IDLE_S`로 바꿀 수 있게만 했다(기본 60 s). 응답 없는 조회 한 번이 최대 15 s 걸리므로 마지막 조회가 제한을 그만큼 넘길 수 있다. G12는 주행 쪽을 `compute_path_keep` 서버가 보인 뒤에 켠다. Gazebo 보통 시작에서는 그 서버가 1.3 ~ 4.1 s 뒤에 보였다(`results/2026-12-06/bt_start_order/run_1207/judge.txt`. 일부러 30 s 늦춘 판은 33.3 s). Pi 4에서 걸리는 시간은 아직 잰 적이 없다. 60 s 안에 IDLE이 안 되면 판정 줄로 어디서 섰는지 먼저 보고, 늘려서 다시 할지는 사용자가 정한다.

## 1. 공통 준비

### 1.1 변수와 작업 폴더

준비: 새 bash 터미널. 아래 변수는 터미널마다 다시 붙여 넣는다.

```bash
PD=/home/ane/ros2camp/podedrive_ws/src/roscamp-pode-drive   # 학원 PC의 pode-drive 체크아웃
WT=/home/ane/ros2camp/wt
P1=pinky@192.168.0.200; P2=pinky@192.168.0.201; P3=pinky@192.168.0.202
RB=$WT/rw-runbook-1210   # 이 실행서 브랜치: stack_check.sh, start_judge.py, kit_check.sh, robot_cpu_trim.sh
OUT=$HOME/real_1210; mkdir -p $OUT   # 오늘 기록과 가져온 launch 기록
```

명령(아침 한 번):

```bash
git -C $PD fetch origin
if [ -d $RB ]; then [ -z "$(git -C $RB status --porcelain)" ] && git -C $RB checkout --detach origin/docs/real-runbook-2026-12-10 || echo "멈춤: rw-runbook-1210이 깨끗하지 않다"; else git -C $PD worktree add --detach $RB origin/docs/real-runbook-2026-12-10; fi
for d in rw-main fw-amcl-real rw-runbook-1210; do echo "$d $(git -C $WT/$d rev-parse --short=8 HEAD) [$(git -C $WT/$d status --porcelain | wc -l)]"; done
```

확인할 출력: `rw-main ab591b4f [0]`, `fw-amcl-real d4974937 [0]`, `rw-runbook-1210 <이 브랜치 끝> [0]`. 대괄호 안 숫자는 고친 파일 수다(0이어야 한다). `rw-main`이 없거나 다르면 12-07 실행서 1.1절 명령으로 맞춘다.

되돌리기: `git -C $PD worktree remove $RB`(오늘 판이 모두 끝난 뒤, 사용자가 말할 때).

### 1.2 함수 (터미널마다 붙여 넣는다)

```bash
SUPER=1 source $WT/rw-main/tools/real_pode/pc_env.sh
declare -A SSH=([pode1]=$P1 [pode2]=$P2 [pode3]=$P3)
declare -A SLOT=([pode2]=P-1 [pode1]=P-2 [pode3]=P-3)
declare -A XY=([P-1]="0.12 0.10" [P-2]="0.38 0.10" [P-3]="0.64 0.10")
declare -A LOG=()   # 로봇마다 이번 launch 기록 경로(pode_start가 채운다)

# 스택 보기 · 내리기: pid 파일이 아니라 ps로 찾는다(0.1절 1번). 끝 코드 0 스택 없음, 1 돎, 3 그 밖의 ROS 프로세스만 있음, 그 밖은 확인 못 함
pode_ps()   { timeout -k 2 20 ssh -o ConnectTimeout=5 "$1" bash -s check < $RB/tools/real_pode/stack_check.sh; }
# pode_down: stop.sh · bag_record.sh stop 뒤 확인. 우리 그룹이 남았다고 나오면(끝 코드 1, 또는 끝 코드 3에 pid 파일 그룹이 살아 있음) 신호는 더 보내지
# 않고 3 s마다 다시 본다. 다시 보는 조회는 남은 시간 안에서만 기다리므로 모두 30 s(+ 끊기 2 s) 안에 끝난다. 그래도 남으면 그 끝 코드로 실패한다
pode_down() {
  local f rc t0 left n=0; f=$(mktemp) || return 2
  timeout -k 5 90 ssh -o ConnectTimeout=5 "$1" bash -s stop < $RB/tools/real_pode/stack_check.sh | tee "$f"; rc=${PIPESTATUS[0]}; t0=$SECONDS
  while [ $rc = 1 ] || { [ $rc = 3 ] && grep -q '그룹이 살아 있는데' "$f"; }; do
    sleep 3; left=$((30 - (SECONDS - t0))); [ $left -ge 1 ] || break
    timeout -k 2 $left ssh -o ConnectTimeout=5 "$1" bash -s check < $RB/tools/real_pode/stack_check.sh > "$f"; rc=$?; n=$((n + 1))
    echo "-- 우리 그룹이 남아 다시 봄 $n ($((SECONDS - t0)) s): $(tail -1 "$f")"
  done
  [ $rc = 0 ] || [ $n = 0 ] || cat "$f"
  rm -f "$f"; return $rc
}
down_all()  { local r rc=0; for r in "$@"; do echo "-- $r"; pode_down ${SSH[$r]} || rc=1; done; return $rc; }

pode_state() { timeout -k 2 15 ros2 topic echo /$1/state --qos-reliability best_effort --once --timeout 10 2> /dev/null | sed -n 's/^state: *//p'; }
# pode_wait_idle <로봇> [제한 s, 기본 IDLE_S 또는 60]: 제한 시간까지 2 s 간격으로 본다. 걸린 시간을 찍고, IDLE이 아니면 끝 코드 1
# (조회 한 번이 응답 없이 최대 15 s 걸리므로 마지막 조회가 제한을 그만큼 넘길 수 있다)
pode_wait_idle() {
  local t0=$SECONDS lim=${2:-${IDLE_S:-60}} s
  while [ $((SECONDS - t0)) -lt $lim ]; do
    s=$(pode_state $1); echo "$1 state=${s:-응답 없음} ($((SECONDS - t0)) s)"; [ "$s" = IDLE ] && return 0; sleep 2
  done
  echo "!!! $1 이 ${lim} s 안에 IDLE이 되지 않았다($((SECONDS - t0)) s). 다음 로봇을 켜지 않는다"; return 1
}
# batt_ok <로봇>: 배터리 %를 찍고, 50 % 밑이거나 읽지 못하면 끝 코드 1(스택이 떠 있을 때만 읽힌다)
batt_ok() {
  local v; v=$(timeout -k 2 15 ros2 topic echo /$1/battery/percent --once --timeout 10 2> /dev/null | sed -n 's/^data: *//p' | head -1)
  echo "$1 battery=${v:-못 읽음} %"
  [ -n "$v" ] && awk -v v="$v" 'BEGIN { exit !(v >= 50) }'
}

# pode_start <로봇> <x> <y>: 스택이 없을 때만(pode_ps 끝 코드 0) 북쪽 방향으로 띄우고 start.sh가 알려 준 기록 경로를 LOG에 둔다
pode_start() {
  local r=$1 out c
  pode_ps ${SSH[$r]} > $OUT/ps_before_$r.txt; c=$?
  [ $c = 0 ] || { cat $OUT/ps_before_$r.txt; echo "!!! $r: 띄우지 않는다(pode_ps 끝 코드 $c)"; return 1; }
  out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 ${SSH[$r]} "cd ~/nav2fleet_real && ./start.sh $r $2 $3 1.5708") || { echo "$out"; echo "!!! $r start.sh 실패"; return 1; }
  echo "$out"
  LOG[$r]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
  [ -n "${LOG[$r]}" ] || { echo "!!! $r: start.sh 출력에 기록 경로가 없다"; return 1; }
}

# pode_judge <로봇> <이름> <몸이 선 자리> [--swap]: 이번 launch 기록을 가져와 판정하고 결과를 $OUT/judge.log에 더한다
pode_judge() {
  local r=$1 tag=$2 slot=$3; shift 3
  [ -n "${LOG[$r]:-}" ] || { echo "!!! $r: launch 기록 경로를 모른다"; return 2; }
  timeout -k 2 60 scp -q ${SSH[$r]}:"${LOG[$r]}" $OUT/${tag}_$r.log || { echo "!!! $r 기록을 가져오지 못했다"; return 2; }
  python3 $RB/tools/real_pode/start_judge.py $OUT/${tag}_$r.log --ns $r --slot $slot "$@" | tee -a $OUT/judge.log
  return ${PIPESTATUS[0]}
}

# judge.log에는 시도마다 "== START <이름> ..." 줄과, 로봇마다 "== CELL <이름> <로봇> IDLE=<끝 코드> JUDGE=<끝 코드>" 줄을 남긴다.
# 한 칸의 합격 = 그 이름의 마지막 START 뒤에 IDLE=0 JUDGE=0인 CELL 줄(3.1절: G12 · G11 합격과 상태 IDLE)
# jlog: judge.log에 한 줄 더하고 화면에도 찍는다. 쓰지 못하면(디스크 참 등) 끝 코드 1이고 시도를 멈춘다
jlog() { echo "$*" | tee -a $OUT/judge.log; [ ${PIPESTATUS[1]} = 0 ] || { echo "!!! judge.log에 쓰지 못했다. 시도를 멈춘다"; return 1; }; }

# round5 <회차> <로봇...>: 5단계 한 회차(3.2 · 3.3절). 적은 순서대로 한 대씩 띄우고(앞 로봇 IDLE 뒤 다음) 기록을 판정한다.
# 하나라도 합격이 아니면 그 자리에서 서고 뒤 로봇은 켜지 않는다. 켠 로봇은 그대로 둔다(출력을 보고 3.1절 규칙대로 정한 뒤 down_all)
round5() {
  local n=$1 r s w j; shift
  jlog "== START s5_n$n $(date +%H:%M:%S) 로봇 $*" || return 1
  for r in "$@"; do
    s=${SLOT[$r]}
    pode_start $r ${XY[$s]} || { jlog "== CELL s5_n$n $r START=실패"; return 1; }
    pode_wait_idle $r; w=$?
    pode_judge $r s5_n$n $s; j=$?
    jlog "== CELL s5_n$n $r IDLE=$w JUDGE=$j" || return 1
    [ $w = 0 ] && [ $j = 0 ] || { echo "!!! 회차 $n $r: IDLE 끝 코드 $w, 판정 끝 코드 $j. 뒤 로봇은 켜지 않았다" | tee -a $OUT/judge.log; return 1; }
  done
  echo "== 회차 $n 끝: 모두 합격" | tee -a $OUT/judge.log
}

# judge_sum <이름 앞머리> <번호...> -- <로봇...>: 번호 × 로봇마다, 그 이름의 마지막 시도(START)에서 나온 CELL 줄을 보인다.
# 칸이 없거나(시도가 그 로봇 전에 섬) IDLE=0 JUDGE=0이 아니면 끝 코드 1. 앞선 시도의 합격은 세지 않는다
judge_sum() {
  local pre=$1 n r line rc=0 nums=() robots=(); shift
  while [ $# -gt 0 ] && [ "$1" != -- ]; do nums+=("$1"); shift; done; shift; robots=("$@")
  for n in "${nums[@]}"; do for r in "${robots[@]}"; do
    line=$(awk -v t="$pre$n" -v r="$r" '$1 == "==" && $2 == "START" && $3 == t { c = "" }
      $1 == "==" && $2 == "START" && $3 == t { st = 1 }
      st && $1 == "==" && $2 == "CELL" && $3 == t && $4 == r { c = $0 } END { print c }' $OUT/judge.log 2> /dev/null)
    echo "$pre$n $r: ${line:-없음}"
    [[ $line == *" IDLE=0 JUDGE=0" ]] || rc=1
  done; done
  [ $rc = 0 ] && echo "모두 합격" || echo "!!! 빠졌거나 합격이 아닌 칸이 있다"
  return $rc
}
```

- `pode_start`는 시작 좌표를 늘 손으로 준다. `start.sh`에 로봇 이름만 주면 쓰는 기본 자리(`NO_MOTION=1`일 때 pode1 = 0.12, pode2 = 0.38)는 실물 자리표(pode2 = P-1, pode1 = P-2)와 다르다 [확정, `ab591b4f:tools/real_pode/start.sh` 36 ~ 44줄]. 그래서 이름만 주는 꼴은 쓰지 않는다.
- `pode_judge` 끝 코드: 0 둘 다 합격, 1 하나라도 불합격, 3 판정 못 함, 2 기록 없음 · 인자 오류.

### 1.3 디스커버리 서버와 ssh 접속

```bash
ss -lun | grep ':11811 ' || bash $WT/rw-main/tools/real_pode/discovery_server.sh   # 없을 때만, 이 터미널을 하루 내내 둔다
grep -q 'real_week_runbook' ~/.ssh/config && ssh $P2 true && ssh -O check $P2   # 12-07 실행서 1.3절 ssh 묶음이 있는지
```

확인할 출력: `ss` 한 줄(UDP 11811), `Master running (pid=...)`. ssh 묶음이 없으면(`grep`이 아무것도 찍지 않고 끝남) 12-07 실행서 1.3절을 그대로 한다.

되돌리기: 서버 터미널에서 Ctrl+C. ssh 묶음은 8절에서 지울지 묻는다.

### 1.4 세 대 상태 보기 (오늘 첫 일, 그리고 판 묶음마다 앞에)

```bash
for r in pode2 pode1 pode3; do echo "== $r"; ssh -o ConnectTimeout=5 ${SSH[$r]} 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT 2>/dev/null; vcgencmd get_throttled; vcgencmd measure_temp'; pode_ps ${SSH[$r]}; echo "$r pode_ps 끝 코드 $?"; done 2>&1 | tee -a $OUT/day.log
for r in pode2 pode1 pode3; do $RB/tools/real_pode/kit_check.sh ${SSH[$r]} $WT/rw-main; done 2>&1 | tee -a $OUT/day.log
```

확인할 출력(로봇마다):

- `ab591b4f`, `throttled=0x0`, 온도 70 °C 아래.
- `판정: 스택 없음`과 `pode_ps 끝 코드 0`.
- `kit_check.sh`가 `같음: 로봇 소스 = ab591b4f`.

다르게 나올 때:

- **끝 코드 3**(`판정: 우리 스택 없음, 그 밖의 ROS 프로세스 있음`): 목록의 명령 줄을 본다.
  - `ros2 launch pinky_bringup ...` 같은 팀원 것이면 끄지 않는다(다른 폴더에서 띄운 `real_pode.launch.py`, 키트 밖 bag 녹화도 여기에 나온다). 팀원에게 꺼 달라고 부탁하고 다시 `pode_ps`가 0인지 본다.
  - 오늘 안에 비지 않으면 그 로봇은 쓰지 않는다. pode1이면 3.3절(두 대)로 간다.
  - `!!! pid 파일: ... 우리 launch가 아니다` 줄과 함께 우리 것(`nav2fleet_ws` · `component_container` 등)만 남았다면, 우리 launch만 죽고 자식이 남은 것이다. 그 그룹을 내릴지 사용자가 정한다(`ssh <로봇> 'kill -TERM -- -<그룹>'`).
- **끝 코드 1**(`판정: 스택 돎`): 우리 스택이 떠 있다. 누가 띄웠는지(팀 통합 시험 등) 먼저 묻고, 우리 것이면 `pode_down <ssh 대상>`.
- **그 밖의 끝 코드**(2, 124, 255): ssh나 확인이 실패했다. 그 로봇은 다시 확인하기 전까지 쓰지 않는다.
- **`kit_check.sh`가 `다름`**: 누군가 로봇 소스를 바꿨다. 판을 돌지 않고 사용자에게 알린다. 다시 배포할지는 사용자가 정한다(2절, **[사용자 확인]**).

## 2. 배포 공통 절차 (옛 2절)

`<SRC>`는 보낼 작업 폴더, `<R>`은 ssh 대상, `<SHA>`는 그 폴더의 HEAD 앞 8자다. **배포는 늘 [사용자 확인]이다.**

```bash
{ pode_down <R> \
  && [ "$(git -C <SRC> rev-parse --short=8 HEAD)" = <SHA> ] \
  && [ -z "$(git -C <SRC> status --porcelain)" ] \
  && <SRC>/tools/real_pode/deploy.sh <R> \
  && ssh <R> 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh <R> "echo <SHA> > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh <R> <SRC>; } || echo "멈춤: <R> 배포 · 빌드 · 확인 중 한 단계가 실패했다. 위 출력에서 어디인지 보고 처음부터 다시 한다"
```

- 첫 단계 `pode_down`이 `판정: 스택 없음`(끝 코드 0)일 때만 배포한다. 옛 절차는 1.4절 pid 파일 확인을 따로 보았다.
- 한 단계가 실패하면 뒤 단계(특히 `SOURCE_COMMIT` 쓰기)는 돌지 않는다.
- 확인할 출력: `deploy.sh`의 `HEAD <SHA> -> <R>`과 `복사 끝`, `colcon build`의 `Summary: N packages finished`(`failed` 없음), `kit_check.sh`의 `같음: 로봇 소스 = <SHA>`, `멈춤:` 없음.
- C++ 빌드가 시험 쪽에서 막히면 `colcon build --cmake-args -DBUILD_TESTING=OFF`(`docs/STATUS.md` "실물 쪽 주의").

## 3. 5단계: G12 + G11 맞는 자리, 3회 (옛 10.3 · 10.2 앞부분)

### 3.1 무엇을 보고, 무엇이 합격인가 (판 전에 이 문서로 커밋한 기준)

- **G12(bt_navigator 켜는 순서):** 주행 쪽 lifecycle manager가 `compute_path_keep` 서버가 보인 뒤에 켜지는가. Gazebo 판정 합격(12-07, `results/2026-12-06/bt_start_order/run_1207/judge.txt`: 버그 재현 판 FAIL, 늦은 서버 판 PASS, 세 대 cold 5/5).
- **G11(시작 자리 확인 `loc_trust`, 맞는 자리):** 맞는 자리에 놓은 로봇이 헛경보 없이 그 자세를 믿고 IDLE이 되는가. Gazebo 판정 2회차 합격(12-07, `9e6f4fb0`의 로그 세기 고침 뒤).
- **조건:** 바퀴는 돌지 않는다(goal 없음). 관제도 띄우지 않는다. 까닭: Gazebo G11 판(`results/2026-12-06/loc_trust/gz/run_g11.sh` 10줄 `fleet:=false`)과 같은 조건이다. 관제가 없으면 로봇은 다른 로봇 자리(`/fleet/robots`)를 모르므로, "자리를 다른 로봇이 차지함" 판단은 이 판에서 보지 않는다.
- **왜 실물인가:** 두 기능 모두 Gazebo에서 합격했고, 남은 것은 Pi 4 시작 시간과 실물 라이다(거리 배율 0.958)에서 같은 줄이 나오는지다. 실물에서만 볼 수 있다.
- **판 수:** 쓰는 로봇마다 3회(사용자 지시). 회차마다 세 대(또는 두 대)를 한 대씩 새로 띄운다(cold start).

| 판정 | 합격 줄(로봇 launch 기록 `~/nav2fleet_real/logs/launch_HHMMSS.log`) | 불합격 줄 |
|---|---|---|
| G12 | `/<로봇>/compute_path_keep is up after X s, starting /<로봇>/lifecycle_manager_navigation`과 `/<로봇>/lifecycle_manager_navigation startup succeeded`, 그리고 상태 IDLE | `Error loading XML`, `action server not available after waiting`, `Failed to change state for node: bt_navigator`, `Failed to bring up all requested nodes`, `startup failed, resetting it`, `reset failed too`, `gave no answer`, `could not be sent`, `real_pode: a process ended, shutting everything down` 중 하나라도 |
| G11 | `start pose check on`이 있고, `start pose trusted: score S over N beams at (x, y, D deg)`가 모두 자기 자리에서 0.05 m · 5° 안 | `START_POSE_SUSPECT`(헛경보), `start pose recovery: AMCL set to ...`, `start pose recovery refused`, 자리 밖 자세를 믿음 |

- 줄은 `ab591b4f` 코드에서 그대로 옮겼다: G12는 `pode/pode_nav_config/launch/start_order.py` 77 ~ 97줄(launch 쪽 기록이라 로봇 log_level과 상관없이 찍힌다), 불합격 넷은 `results/2026-12-06/bt_start_order/check_log.sh`와 같다. G11은 `pode/pode_fsm/pode_fsm/loc_trust.py` 339 ~ 367줄과 `loc_trust_ros.py` 82줄이다(`pode_fsm`은 log_level을 받지 않아 INFO가 찍힌다). 허용 오차 0.05 m · 5°는 Gazebo `g11_judge.py`와 같다.
- `Managed nodes are active`는 보지 않는다. 실물 Nav2 log_level 기본이 `warn`이라 이 INFO 줄은 찍히지 않는다(`real_pode.launch.py` 134줄).
- **전체 합격:** 쓴 로봇 모두, 3회 모두 G12 · G11 합격.
- **멈추는 규칙:**
  - 틀린 자리를 믿거나 틀린 자리로 다시 놓으면(G11 불합격 중 헛경보가 아닌 것) 그 자리에서 모두 멈추고 사용자에게 알린다.
  - G12 불합격은 1회만 나도 그 로봇을 멈추고 기록한다.
  - 맞는 자리 헛경보(`START_POSE_SUSPECT`)는 기록하고 다음 회차로 간다. 같은 로봇에서 2회 나면 그 로봇의 G11을 멈춘다. 헛경보는 이미 알려진 열린 문제다(라이다 배율 0.958 헤드리스 2/36, `ab591b4f:docs/merge_2026-12-07.md` 151줄).
  - 60 s 안에 IDLE이 안 되면 판정 줄로 어디서 섰는지 보고, 그 로봇을 `pode_down`으로 내린다.
  - 판정 못 함(기록 잘림 등)은 그 회차만 한 번 더 한다.
- 실물에서는 "서버가 늦게 뜨는" 판(Gazebo `new_late`)을 만들 수 없다. 그 판의 `plan_keep_delay_s`는 `real_pode.launch.py`가 넘기지 않는 시험용 인자다(`NAV2_ARGS` 37 ~ 40줄). 그래서 실물 확인은 보통 시작 3회다.

### 3.2 세 대로 (pode1을 쓸 수 있을 때)

준비: 1.4절에서 세 대 모두 `pode_ps` 끝 코드 0. 로봇을 pode2 → P-1, pode1 → P-2, pode3 → P-3에 북쪽으로 놓는다. 회차 사이에는 옮기지 않는다.

```bash
round5 1 pode2 pode1 pode3 && down_all pode3 pode1 pode2   # round5는 1.2절 함수
round5 2 pode2 pode1 pode3 && down_all pode3 pode1 pode2
round5 3 pode2 pode1 pode3 && down_all pode3 pode1 pode2
```

- 세 줄은 하나씩 친다. 회차가 `!!!`로 서면 출력을 보고 3.1절 멈추는 규칙대로 정한 뒤 `down_all pode3 pode1 pode2`로 내린다.
- 확인할 출력(로봇마다):
  - `pode_start`: `started (speed 0.12 m/s, group <번호>), log /home/pinky/nav2fleet_real/logs/launch_HHMMSS.log`.
  - `pode_wait_idle`: `state=LOCALIZING`이 몇 번 나온 뒤 `state=IDLE (N s)`.
  - 판정: `G12 합격: /pode2/compute_path_keep X s 뒤 보임 → ... startup succeeded, 실패 표지 0, 기다림 경고 K줄`, `G11(normal) 합격: P-1 (0.12, 0.10, 90 deg)에서 믿음: score S / N beams, 의심 0`, `== JUDGE ... G12=합격 G11=합격 up_after_s=X score=S`.
  - 칸 기록: `== CELL s5_nN <로봇> IDLE=0 JUDGE=0`(IDLE · 판정 끝 코드가 둘 다 0이어야 그 칸이 합격이다).
  - `down_all`: 로봇마다 `판정: 스택 없음`.
- 셈(세 회차 뒤):

```bash
judge_sum s5_n 1 2 3 -- pode2 pode1 pode3   # 회차 × 로봇 9칸이 모두 있고 "모두 합격"이어야 5단계 합격(두 대는 3.3절)
grep '== JUDGE' $OUT/judge.log | grep 's5_n' | sed 's/.*ns=\([a-z0-9]*\).*up_after_s=\([^ ]*\) score=\([^ ]*\).*/\1 \2 \3/'   # 로봇 · 서버 뜬 시간 · score 기록
```

- 되돌리기: 없다(코드 · 설정을 바꾸지 않는다). 기능을 끄는 길만 적는다. G11은 `LOC_TRUST=0 ./start.sh ...`, G12는 `PLAN_KEEP=0 ./start.sh ...`이다. 뒤의 것은 길 유지 노드도 함께 끈다(`start.sh`에는 `bt_after_plan_keep`만 끄는 변수가 없다).
- 서버가 끝내 뜨지 않으면 시간 제한 없이 5 s마다 `... is not up after N s, ... waits` 경고가 찍히고 로봇은 LOCALIZING에 남는다(`bt_start_order/README.md` "서버가 끝내 뜨지 않을 때"). 판정은 `G12 판정 못 함: ... 기다림 경고 K줄`로 나온다. 그 로봇을 `pode_down`으로 내리고 사용자에게 알린다.

### 3.3 두 대로 (pode1을 못 쓸 때: pode2 + pode3)

준비: pode2 → P-1, pode3 → P-3. P-2는 비워 둔다(pode1은 경기장 밖이나 P-2 그대로 전원 끔. 어느 쪽인지 기록에 적는다).

```bash
round5 1 pode2 pode3 && down_all pode3 pode2
round5 2 pode2 pode3 && down_all pode3 pode2
round5 3 pode2 pode3 && down_all pode3 pode2
```

확인할 출력은 3.2절과 같다. 셈은 `judge_sum s5_n 1 2 3 -- pode2 pode3`(6칸)이다. 기록 머리에 `두 대(pode1 없음)`라고 적는다: `echo "== 5단계 두 대: pode1 없음(<까닭>)" >> $OUT/judge.log`.

## 4. G11 자리 바꿈 시험 (옛 10.2)

- **채울 조건:** Gazebo G11 합격. 12-07 2회차 합격으로 찼다. 이 절은 3절에서 그 로봇의 G11이 헛경보 없이 합격한 뒤에 한다.
- **무엇:** 로봇 몸은 자기 자리에 두고 **시작 좌표만 다른 자리로 준다.** 시작 좌표가 0.26 m 어긋나므로 시작 자리 확인이 의심하고, 몸이 선 자리(다른 로봇이 없는 맞는 자리)로 AMCL을 다시 놓은 뒤 믿어야 한다. Gazebo G11 `b` · `bb` 판(시작 좌표를 x로 +0.26 · −0.26 m 어긋나게 줌)과 같은 꼴이다. 몸을 옮기지 않으므로 바퀴가 돌 일이 없다.
- **판:**
  1. S1 · S2: pode3. 몸은 P-3(0.64), 시작 좌표는 P-2(0.38). 2회.
  2. S3: pode2. 몸은 P-1(0.12), 시작 좌표는 P-2(0.38). 1회.
  - 다른 로봇은 3절 자리 그대로 두고 스택은 내린다. 세 대 판이면 pode1은 P-2에 서 있다(시작 좌표 자리에 다른 로봇이 서 있는 꼴, Gazebo `b` 판과 같다). 두 대 판이면 P-2는 비어 있다. 둘 다 이 시험의 기대는 같다.
- **기대 순서와 합격:** `START_POSE_SUSPECT score=...; stays LOCALIZING, no goals` → `start pose recovery: AMCL set to <몸이 선 자리>` → `start pose trusted: ...`(그 자리에서 0.05 m · 5° 안) → `START_POSE_RECOVERED ...` → IDLE. 의심 없이 시작 좌표를 믿으면 불합격(Gazebo L1), 다른 자리로 다시 놓으면 불합격(Gazebo L0), `start pose recovery refused`도 불합격.
- **멈추는 규칙:** 불합격 1회면 남은 판을 그만두고 사용자에게 알린다. 판정 못 함은 그 판만 한 번 더 한다.

```bash
# swap1 <로봇> <시작 좌표로 줄 자리> <번호>: 몸은 SLOT 자리 그대로, 시작 좌표만 바꿔 띄우고 판정한 뒤 내린다
swap1() {
  local r=$1 claim=$2 n=$3 s=${SLOT[$1]} w j
  jlog "== START swap_s$n $(date +%H:%M:%S) 자리 바꿈: $r 몸 $s, 시작 좌표 $claim(${XY[$claim]})" || return 1
  pode_start $r ${XY[$claim]} || { jlog "== CELL swap_s$n $r START=실패"; return 1; }
  pode_wait_idle $r; w=$?
  pode_judge $r swap_s$n $s --swap; j=$?
  jlog "== CELL swap_s$n $r IDLE=$w JUDGE=$j" || { pode_down ${SSH[$r]}; return 1; }
  pode_down ${SSH[$r]} || { echo "!!! $r 내리기 확인 실패: 다음 판으로 가지 않는다(1.4절로 본다)"; return 1; }
  [ $w = 0 ] && [ $j = 0 ]
}
swap1 pode3 P-2 1 && swap1 pode3 P-2 2 && swap1 pode2 P-2 3
```

- 확인할 출력:
  - `pode_wait_idle`: `state=LOCALIZING`이 이어지다가 `state=IDLE`. 다시 놓은 뒤 확인을 한 번 더 하므로 3절보다 몇 초 늦을 수 있다.
  - 판정: `G11(swap) 합격: START_POSE_SUSPECT → AMCL set to P-3 → (0.64, 0.10, 90 deg)에서 믿음 (score S / N beams) → START_POSE_RECOVERED`. G12도 `합격`이어야 한다.
  - 칸 기록: `== CELL swap_sN <로봇> IDLE=0 JUDGE=0`.
  - `pode_down`: `판정: 스택 없음`.
- (보조) 판 동안 다른 터미널에서 `ros2 topic echo /pode3/state --qos-reliability best_effort --field detail`를 띄우면, 의심하는 동안 `START_POSE_SUSPECT ...`, 다시 놓은 뒤 잠시 `START_POSE_RECOVERED ...`가 보인다(`pode_fsm/node.py` 678 ~ 681 · 718 ~ 719줄).
- 셈: `judge_sum swap_s 1 2 -- pode3 && judge_sum swap_s 3 -- pode2`가 둘 다 `모두 합격`이면 합격이다. 한 판을 다시 돌면 그 판의 마지막 시도만 센다.
- 되돌리기: 없다(시작 좌표만 바꿨다). 로봇은 처음 자리 그대로다.

## 5. FollowWall amcl 판과 pode2 되돌리기 (옛 3.3 · 5.3)

계획서 `exp/real-follow-wall-amcl-2026-12-04` `d4974937` `docs/real_follow_wall_amcl_plan_2026-12-04.md` 그대로다. 바꾼 것은 TAG 날짜(`1209`, 지시대로), 스택 보기 · 내리기(`pode_ps` · `pode_down`), 띄우기 전 확인이다. 판정 기준은 계획서 5절이고 판 전에 커밋돼 있다. 결과를 본 뒤 고치지 않는다.

- 무엇을 보나: 청소 로봇 AMCL만 `transform_tolerance` 1.0 → 0.3, `update_min_d` 0.15 → 0.05(c2c4 보고서 11.8.17의 `amcl`).
- **준비(판 전 한 번):**
  - pode1 · pode3에 우리 스택이 떠 있으면 그것만 내린다: `for r in pode1 pode3; do pode_ps ${SSH[$r]}; [ $? = 1 ] && pode_down ${SSH[$r]}; done`. 끝 코드 3(팀원 bringup 등 우리 것이 아님)은 끄지 않는다. 그 로봇이 경기장 안에 있으면 다음 줄대로 사용자가 정한다.
  - 계획서에는 판 동안 pode1 · pode3을 어디에 둘지 적혀 있지 않다 [확인: `git show d4974937:docs/real_follow_wall_amcl_plan_2026-12-04.md`에 pode1 · pode3 · P-2 · P-3이 나오지 않음]. 청소 줄과 가장자리 다리에 닿지 않게 둘지(경기장 밖으로 뺄지) 판 전에 사용자가 정한다.
  - 판정 묶음이 다른 날 판과 섞이지 않게 기록 폴더를 본다: `ls $WT/fw-amcl-real/results/2026-12-04/fw_amcl_real/runs/ 2> /dev/null`. `summary.jsonl`이 이미 있으면 `summarize.py judge`가 그 줄도 함께 센다. 사용자에게 보이고 옮길지 정한다(브랜치에는 `runs/`가 없다).

### 5.1 줄자 확인 (다른 모든 것보다 먼저, 사용자와 함께)

pode2를 북쪽 벽과 나란히 놓고, Nav2를 띄우되 goal은 보내지 않는다. 몸 옆과 벽의 틈을 줄자로 2, 3, 4, 6 cm에 맞추고 자리마다 잰다.

```bash
cd $WT/fw-amcl-real
mkdir -p results/2026-12-04/fw_amcl_real/runs   # wall_front.py는 --out 폴더를 만들지 않는다(브랜치에 runs/가 없다)
pode_ps $P2 && ssh $P2 'cd ~/nav2fleet_real && ./start.sh pode2 <놓은 x> <놓은 y> 1.5708'   # 스택 없음을 본 뒤에만 띄운다. 정지 상태로만 쓴다
SUPER=1 NAV2FLEET_WS_SETUP=$HOME/gg_build/fw-amcl-real/install/setup.bash source tools/real_pode/pc_env.sh
pode_wait_idle pode2   # IDLE이 된 뒤에 잰다
for cm in 2 3 4 6; do read -p "틈을 ${cm} cm에 맞춘 뒤 Enter"; for side in 90 270; do
  python3 results/2026-11-26/analysis/wall_front.py --ns pode2 --scans 50 --front $side --width 15 --label gap_${cm}_f${side} --out results/2026-12-04/fw_amcl_real/runs/tape.jsonl; done; done
pode_down $P2   # `판정: 스택 없음`을 본다(줄자 잴 때 중간에 그만둬도 이것부터)
```

- 이때 pode2는 아직 main `ab591b4f`다(배포 전). 줄자 확인은 라이다와 AMCL 지도만 보므로 브랜치와 상관없다(12-07 실행서와 같은 순서).
- 셈: `line_perp_m`이 0.1 m 근처인 쪽(`--front 90`이나 `270`)의 값으로 치우침 = `line_perp_m` − (줄자 틈 + 몸 반폭 0.056 m). 2 · 3 · 4 cm 평균이 `<B>`(mm)다. 6 cm는 기울기 참고 값이다.
- **가기 · 멈추기: 2 · 3 · 4 cm 세 자리 모두 |치우침| ≤ 5 mm면 5.2절로 간다. 하나라도 넘으면 판을 돌지 않고 사용자에게 알린다(배포도 하지 않는다).**

### 5.2 [사용자 확인] pode2에 `d4974937` 배포

```bash
{ pode_down $P2 \
  && [ "$(git -C $WT/fw-amcl-real rev-parse --short=8 HEAD)" = d4974937 ] \
  && [ -z "$(git -C $WT/fw-amcl-real status --porcelain)" ] \
  && $WT/fw-amcl-real/tools/real_pode/deploy.sh $P2 \
  && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh $P2 "echo d4974937 > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh $P2 $WT/fw-amcl-real; } || echo "멈춤: pode2 FollowWall 배포 · 빌드 · 확인 중 한 단계가 실패했다(pode2는 main도 시험 브랜치도 아닐 수 있다. 5.5절로 되돌린다)"
ssh $P2 'source ~/nav2fleet_real/env.sh > /dev/null 2>&1 && ros2 pkg prefix pode_follow_wall'
ssh $P2 'systemctl is-enabled apt-daily.timer apt-daily-upgrade.timer'
```

- 확인할 출력: `kit_check.sh`의 `같음: 로봇 소스 = d4974937`, `ros2 pkg prefix`가 경로 한 줄, 타이머 둘 다 `disabled`. 이 브랜치의 `deploy.sh`는 `pode_follow_wall`을 보낸다.
- 배포하면 pode2의 `MPPI_G=1` 경로는 없다(시험 브랜치에 G 묶음이 없다). 12-09 배포 뒤 이미 없는 상태다.
- PC 작업공간 `~/gg_build/fw-amcl-real`은 12-04에 빌드해 두었다(`--packages-up-to`, 12개 패키지). 다시 빌드할 일이 없으면 건너뛴다.

### 5.3 판 (6판 ABBA, 터미널 셋, 작업 폴더 `$WT/fw-amcl-real`)

판 하나의 명령(TAG와 AMCL만 바꾼다):

```bash
bash results/2026-12-04/fw_amcl_real/scripts/board.sh                          # 1: 판 스위치(STOP으로 시작)
pode_ps $P2 && TAG=1209_fw_off1 AMCL=0 bash results/2026-12-04/fw_amcl_real/scripts/up.sh && pode_wait_idle pode2 && batt_ok pode2 && echo "== 관제 띄워도 됨"   # 2: P-1에 손으로 놓은 뒤
TAG=1209_fw_off1 bash results/2026-12-04/fw_amcl_real/scripts/fleet.sh         # 3: 관제. 터미널 2에 "== 관제 띄워도 됨"이 찍혔을 때만 친다
# 터미널 1에 r → 줄 14개, 가장자리 4다리, 집 → CLEAN_LAPS_END 뒤 터미널 3 Ctrl+C
TAG=1209_fw_off1 bash results/2026-12-04/fw_amcl_real/scripts/down.sh; pode_ps $P2   # 2: 로봇 내림 · 기록 가져오기. down.sh가 실패해도 남은 것을 본다
python3 results/2026-12-04/fw_amcl_real/scripts/summarize.py run 1209_fw_off1 off --tape-bias-mm <B> --contact <사용자가 본 접촉 수>
```

- 판 순서(짝 3개, ABBA): `1209_fw_off1`(AMCL=0) → `1209_fw_on1`(1) → `1209_fw_on2`(1) → `1209_fw_off2`(0) → `1209_fw_off3`(0) → `1209_fw_on3`(1). 켬 판의 `summarize.py run`은 `on`. 기본은 6판이다. 시간이 모자라 짝 2개(앞 넷)에서 멈추는 것은 계획서(3.3절 50줄)가 허용하지만, 그때는 사용자에게 묻고 판정 기록에 판 수가 적다고 적는다.
- 판마다 사용자에게 접촉 여부를 묻고 `runs/run_<TAG>.log`에 한 줄 적은 뒤 그 수를 `--contact`에 넣는다.
- 터미널 2 묶음은 스택 없음 → `up.sh` → IDLE → 배터리 50 % 이상(`batt_ok`, 판마다)을 차례로 보고, 모두 통과해야 `== 관제 띄워도 됨`을 찍는다. 이 줄이 없으면 관제를 띄우지 않고 아래 "판을 도중에 그만둘 때"대로 내린다. 배터리 때문이면 남은 판도 그만둔다(계획서 "배터리가 50 % 밑이면 더 돌지 않는다").
- 한 판 약 10분, 6판 약 1시간 [추측, 계획서 3.3절].
- **확인할 출력:**
  - `pode_ps`: `판정: 스택 없음`(끝 코드 0이어야 `up.sh`가 돈다).
  - `up.sh`: `== <TAG> 올림: pode2 CLEANER=1 AMCL=<0|1> (로봇 소스 = PC HEAD d4974937, ...)`, `amcl transform_tolerance <1.0|0.3>, update_min_d <0.15|0.05>, controller_plugins [... FollowWall ...]`, `== 올림 끝. 주행 전이다`. 로봇 소스가 HEAD와 다르면 `멈춤:`으로 끝나고 아무것도 켜지 않는다. AMCL 값이 다르면 그때는 이미 bag · CPU 기록 · launch가 켜져 있으므로 `down.sh`로 내린다(`up.sh`의 "띄운 값이 이 판의 것인가" 구역).
  - 관제: `CLEAN_LAP_DONE`(`skipped []`), 가장자리 다리 4개, `CLEAN_EDGE_DONE`, `CLEAN_LAPS_END`.
  - `down.sh` 뒤 `pode_ps`: `판정: 스택 없음`. `down.sh`의 `남은 프로세스: N`은 이름으로만 센 값이라 `pode_ps`를 함께 본다.
- **멈추는 규칙(계획서 3.4절):** 닿을 것 같으면 사용자가 판 스위치 `s`(STOP). 그 판은 접촉으로 센다. 접촉이 한 번이라도 나면 남은 판을 모두 그만두고 보고한다. `CLEAN_STUCK`이 5번 넘게 되풀이되면 STOP 후 그 판을 끝낸다(실패로 셈).
- **판을 도중에 그만둘 때(접촉 · STOP · `멈춤:` · Ctrl+C 모두):**
  1. 관제 터미널(3)에서 Ctrl+C로 관제를 끈다.
  2. 터미널 2에서 `TAG=<TAG> bash results/2026-12-04/fw_amcl_real/scripts/down.sh`로 스택 · CPU 기록 · bag을 내리고 기록을 가져온다. 그 판 TAG가 아직 없으면(`up.sh` 앞에서 멈춤) `pode_down $P2`.
  3. `pode_ps $P2`가 `판정: 스택 없음`(끝 코드 0)인지 본다. 1이면 `pode_down $P2`를 한 번 더 친다. 그래도 1이면 로봇을 들어 올리고 전원을 끈다.
  4. 그 뒤에 5.5절로 간다. 내리기 전에 되돌리기(배포)를 하지 않는다.
- 멈춤 명령(판 전에 터미널 둘에 미리 쳐 두고 Enter만, 세 줄은 이어 붙이지 않는다):

```bash
timeout -k 2 5 ros2 topic pub --once /pode2/cmd_vel geometry_msgs/msg/Twist "{}"   # 1 바퀴 멈춤
pode_down $P2                                                                      # 2 스택 · bag 내림과 확인(pid 파일을 믿지 않는다)
timeout -k 2 5 ros2 service call /pode2/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"   # 3 goal 취소(스택이 아직 응답할 때만 뜻이 있다)
```

### 5.4 판정

```bash
grep -o '"tag": "[^"]*"' results/2026-12-04/fw_amcl_real/runs/summary.jsonl | sort | uniq -c   # 1209_fw_ 여섯 TAG가 한 번씩
python3 results/2026-12-04/fw_amcl_real/scripts/summarize.py judge
```

- 첫 줄: `1 "tag": "1209_fw_off1"`처럼 여섯 TAG가 하나씩 나와야 한다. `summarize.py judge`는 `summary.jsonl`의 모든 줄을 세고 여섯 TAG가 다 있는지는 보지 않는다. 빠진 TAG나 다른 TAG가 있으면 판정 전에 사용자에게 보인다.

켬 판마다 기준 2(가장자리 틈 2 ~ 4 cm 비율 ≥ 90 %, 측정 비율 ≥ 80 %), 3(먼 줄 보정 ≤ 5 %), 4(제자리 돌기 다리 최대 ≤ 3 s), 1(`CLEAN_STUCK` 켬 ≤ 끔), 바퀴 끝, 5(접촉 0, 모든 판), T(TF 외삽 켬 ≤ 끔), B(보드 평균 ≤ 90 %, 쓰로틀 비트 없음), M(주기 놓침 0). 모두 채우면 "실물 판에서 후보가 기준을 채움"이다.

### 5.5 [사용자 확인] pode2를 main `ab591b4f`로 되돌리기 (판이 끝나거나 그만둔 뒤 바로)

```bash
{ pode_down $P2 \
  && [ "$(git -C $WT/rw-main rev-parse --short=8 HEAD)" = ab591b4f ] \
  && [ -z "$(git -C $WT/rw-main status --porcelain)" ] \
  && $WT/rw-main/tools/real_pode/deploy.sh $P2 \
  && rsync -a --no-times --checksum --delete $WT/rw-main/pode/pode_follow_wall/ $P2:~/nav2fleet_ws/src/pode/pode_follow_wall/ \
  && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh $P2 "echo ab591b4f > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main \
  && EXTRA_PKGS=pode/pode_follow_wall $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main; } || echo "멈춤: pode2 main 되돌리기가 한 단계에서 실패했다. 위 출력을 보고 처음부터 다시 한다(pode2는 아직 main이 아닐 수 있다)"
```

- 첫 단계 `pode_down`이 `판정: 스택 없음`(끝 코드 0)일 때만 배포한다. main `deploy.sh`는 `pode_follow_wall`을 보내지 않으므로 손으로 보낸다(그러지 않으면 시험 브랜치 것이 남는다).
- 확인할 출력: `판정: 스택 없음`, 두 `kit_check.sh` 모두 `같음: 로봇 소스 = ab591b4f`.
- 개인 main은 오늘 밤 역동기화로 `ab591b4f`보다 앞으로 갈 수 있다. 이 실행서는 로봇에 이미 깔린 `ab591b4f`로 되돌린다. 새 main을 로봇에 올릴지는 따로 사용자가 정한다.
- 되돌리기: 없다(이것이 되돌리기다).

## 6. 자리표시: Lattice pode3 Pi 4 측정 · 짧은 주행

- **채울 조건:** Lattice 2차 Gazebo(`feat/lattice-hall-2026-12-09`, 기준 `results/2026-12-09/lattice_gz/criteria_gz.md`)가 통과하고, pode3 배포를 사용자가 말했을 때.
- **지금(12-10 01:05 확인): 조건이 차지 않았다. 내일 아침 이 절은 건너뛴다.** 그 브랜치 끝 `6aa2c0bb`(12-10 00:34)의 `results/2026-12-09/lattice_gz/README.md` 24줄: Lattice(`lattice_noae_pad0`) 판정 실패. `oo_oi`(O_OUT → O_IN) 5판 중 1판이 10 s 멈춤을 어겼다. 나머지 두 장면과 NavFn 세 장면은 통과했다.
- 채울 내용(조건이 차면):
  - **[사용자 확인]** pode3에 그 브랜치 배포(2절).
  - `ros2 pkg prefix nav2_smac_planner`(12-09에 있음을 확인했다).
  - `plan_time.py` Pi 4 계획 시간 측정. 순서는 그 브랜치 `docs/lattice_prep_2026-12-09.md` 4절, 자리는 P-3이다.
  - 짧은 주행 판 기준(판 전에 커밋).
  - **[사용자 확인]** pode3을 main `ab591b4f`로 되돌림(2절).

## 7. 자리표시: 회전 안전 실물 확인

- **채울 조건:** `feat/rotate-safe-2026-12-10`(12-10 새벽 집 PC 창 1, 바탕 `eff4883f`)이 설계 메모 → 단위 → 헤드리스 → Gazebo 기준을 통과하고, 어느 로봇에 어느 커밋을 올릴지 사용자가 정했을 때.
- **지금(12-10 01:05 확인): 조건이 차지 않았다.** 그 브랜치는 원격에 아직 없다. 바탕 `eff4883f`는 청소 정적 회피 브랜치(`feat/cleaner-simplify-2026-12-09`)라 main이 아니다. 그대로 올리면 main에 없는 청소 고침이 함께 올라간다.
- 채울 내용(조건이 차면):
  - **[사용자 확인]** 배포(2절).
  - 기본 끔 스위치를 켜는 법.
  - 회전이 나는 세 곳(출발 방향 맞추기 · 크게 꺾이는 곳 · 도착 방향 맞추기)을 보는 짧은 장면과 판 기준(판 전에 커밋).
  - **[사용자 확인]** main `ab591b4f`로 되돌림.

## 7.5 MPPI(A3f · A3e) · 라티스 실물 4칸 (사용자 배포 신호로만)

- 계획 · 시뮬과 다른 점: `exp/mppi-a3-real-2026-12-10`의 `docs/mppi_a3_real_plan_2026-12-10.md`. 판정 기준과 칸마다 돌리는 조건(판 전 고정): 같은 브랜치 `results/2026-12-10/mppi_a3_real/criteria.md`.
- 작업 폴더: `A3=$WT/mppi-a3-real-1210`(그 브랜치). 로봇 pode2, 몸은 P-1 (0.12, 0.10, 북쪽).
- **배포 신호(사용자)와 MPPI 블록 `V`:**
  - "4칸 배포해": `V=f`(A3f, 사용자가 A3e를 말하면 `V=e`). NavFn 칸 둘부터 돌고, 라티스 칸은 시뮬 결과가 와서 조건을 채우면 돈다.
  - "A3f로 배포해": `V=f`. NavFn 칸 둘.
  - "A3e로 배포해": `V=e`. NavFn 칸 둘. 기록에 "시뮬 hall 회전 미달, 사용자 결정으로 실물 확인"을 적는다.
- **칸 조건(criteria.md):** rpp_lattice는 라티스 4차(RPP) 시뮬 통과, mppi_lattice는 MPPI(A3f) + 라티스 합친 시뮬 확인 통과일 때만 돈다. 조건을 채운 칸만 `CELLS=<칸>`으로 돈다.
- **오늘(12-10 저녁 사용자 결정):** "A3f로 배포해". `V=f`, 칸은 `C=navfn`(rpp_navfn → mppi_navfn) 둘뿐이다. 라티스 칸 둘은 돌지 않는다(라티스 4차 미달: M_E → Q2 5판 가운데 1판이 진열대 모서리에 닿음, 라티스는 시연에서 빠짐).
  - 순서: 7.5.1 배포 → 7.5.1b 시작 판정(띄우기만) → 보고하고 멈춤 → 사용자가 "시작해"라고 하면 7.5.2 · 7.5.3.
  - **18:1x 사용자 결정:** 칸 순서를 mppi_navfn → rpp_navfn으로 바꾼다. 칸마다 따로 띄운다: 먼저 `C=mppi_navfn`, rpp_navfn은 사용자가 시작하라고 할 때 `C=rpp_navfn`. 회전 한도의 RPP 값은 뒤의 rpp_navfn에서 가져온다.
  - 판마다 `WAIT_GO=1 BAG_COSTMAP=1`을 준다. 스택이 IDLE이 된 뒤 사용자가 "카트 놓았다"고 하면 `echo "카트 놓음 $(date +%T)" > $R3/go_$T`로 첫 goal을 보내게 한다. costmap 때문에 토픽이 빠지거나 판이 느려지면 다음 판은 `BAG_COSTMAP=0`.
  - 경기장에 정적 장애물이 3개쯤 있다. 지도에 넣지 않고 라이다로 보고 피한다.
  - 최종 규칙(criteria.md): A3f가 실물 기준을 채우면 시연은 MPPI(A3f) + NavFn, 못 채우면 RPP + NavFn이다.

### 7.5.1 [사용자 확인] pode2에 4칸 키트 배포

```bash
A3=$WT/mppi-a3-real-1210; V=f   # 신호가 "A3e로 배포해"면 V=e
A3C=$(git -C $A3 rev-parse --short=8 HEAD); echo "배포할 커밋 $A3C, MPPI 블록 $V"
ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT'   # 배포 전 표식: ab591b4f여야 한다(적어 둔다)
{ pode_down $P2 \
  && [ -z "$(git -C $A3 status --porcelain)" ] \
  && $A3/tools/real_pode/deploy.sh $P2 \
  && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh $P2 "echo $A3C > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh $P2 $A3; } || echo "멈춤: pode2 배포 · 빌드 · 확인 중 한 단계가 실패했다(pode2는 main도 이 키트도 아닐 수 있다. 7.5.5로 되돌린다)"
ssh $P2 'source ~/nav2fleet_real/env.sh > /dev/null 2>&1 && ros2 pkg prefix pode_delay_comp && S=$(ros2 pkg prefix pode_nav_config)/share/pode_nav_config/params && ls $S/mppi_a3.yaml $S/lattice/diff_r005_res0025.json && grep -c "FollowPathMPPI_G_settle_A3_e" $S/mppi_a3.yaml && grep -c "MPPI_A3\|PLANNER" ~/nav2fleet_real/start.sh && grep -c plan_keep/decision $(ros2 pkg prefix pode_plan_keep)/lib/python3*/site-packages/pode_plan_keep/node.py'
```

- 확인할 출력: `판정: 스택 없음`, `kit_check.sh`의 `같음: 로봇 소스 = <A3C>`(패키지 목록에 `pode/pode_delay_comp`가 들어 있다), 경로 세 줄, 그리고 0보다 큰 수 세 줄(A3f · A3e 블록 이름, start.sh 선택지, keeper 판단 토픽).

### 7.5.1b 배포 뒤 시작 판정 (띄우기만, 주행 없음)

- pode2 몸이 P-1에 북쪽으로 서 있어야 한다. 판과 같은 명령(`MPPI_A3=$V`, NavFn)으로 띄워 G12 · G11을 판정하고, 들어간 파라미터 · 배터리 · 온도를 본 뒤 내린다. goal은 보내지 않는다.

```bash
T0=a3${V}_deploy
jlog "== START $T0 $(date +%H:%M:%S) 배포 뒤 시작 판정(띄우기만): pode2 몸 P-1, MPPI_A3=$V, 로봇 소스 $(ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
if pode_ps $P2 > $OUT/ps_before_$T0.txt; then
  out=$(timeout -k 5 60 ssh -o ConnectTimeout=5 $P2 "cd ~/nav2fleet_real && MPPI_A3=$V ./start.sh pode2 0.12 0.10 1.5708 0.12"); echo "$out"
  LOG[pode2]=$(sed -n 's/.*, log \(\/.*\)$/\1/p' <<< "$out" | tail -1)
  pode_wait_idle pode2 180; w=$?
  pode_judge pode2 $T0 P-1; j=$?
  jlog "== CELL $T0 pode2 IDLE=$w JUDGE=$j"
  batt_ok pode2
  B=FollowPathMPPI_G_settle_A3_e; [ $V = f ] && B+=_f
  for q in "controller_server controller_plugins" "controller_server $B.angular_disengage_threshold" "controller_server $B.max_angular_accel" \
           "bt_navigator default_nav_to_pose_bt_xml" "planner_server GridBased.plugin" "global_costmap/global_costmap footprint_padding"; do
    set -- $q; echo "$2 = $(timeout 15 ros2 param get /pode2/$1 $2 2>&1 | tr -s "\n" " ")"; done
  ssh $P2 'vcgencmd measure_temp; vcgencmd get_throttled'
  pode_down $P2
else cat $OUT/ps_before_$T0.txt; echo "멈춤: pode2에 스택이 이미 있거나 확인하지 못했다. 띄우지 않았다"; fi
```

- 확인할 출력:
  - `CELL ... IDLE=0 JUDGE=0`, 배터리 50 % 이상.
  - controller 목록에 `$B`와 `FollowPathGoal`, 풀림 문턱 `0.2`, 회전 가속 `3.2`(A3e면 `2.0`), 트리 이름 `nav2_tree_mppi_a3${V}_`, `nav2_navfn_planner::NavfnPlanner`, padding `0.01`.
  - 온도 70 °C 이하, 마지막에 `판정: 스택 없음`.
- 되돌리기: 마지막 `pode_down`이 내린다.

### 7.5.2 판 전

1. 시연 카트(0.12 × 0.10 × 0.25 m)를 놓는다. map x 0.799 ~ 0.919, y 0.264 ~ 0.364(가운데 (0.859, 0.314))다. 0.12 m 면을 동서(x) 방향으로, 남쪽 서쪽 진열대(W) 남쪽 면에 붙이고, 진열대 양 끝에서 0.095 m씩 안쪽에 둔다. 남은 틈(카트 남쪽 면 ~ 남쪽 벽)은 0.264 m다.
2. pode2 몸을 P-1에 북쪽으로 둔다. 디스커버리 서버(1.3절)가 떠 있어야 한다. 충전기는 뺀다.
3. 온도: `ssh $P2 vcgencmd measure_temp`가 70 °C 이하여야 한다(넘으면 스크립트가 띄우지 않는다. 식힌 뒤 다시). 칸 사이에는 스크립트가 온도를 보고 70 °C 아래로 내려갈 때까지 기다린다.
4. 명령 순서만 본다: `DRY=1 MPPI_A3=$V CELLS=navfn $A3/results/2026-12-10/mppi_a3_real/scripts/run_a3.sh | less`

### 7.5.3 판

- **고를 것:** `C`는 돌 칸이다. 처음은 `C=navfn`(rpp_navfn → mppi_navfn, 어림 30 ~ 35분)이다. 라티스 칸은 시뮬 조건을 채운 칸만 같은 배포에서 돈다: `C=rpp_lattice`(라티스 4차만 통과) 또는 `C=lattice`(둘 다 통과). NavFn 칸과 한 번에 돌려면 `C=all`이다. `R`은 같은 칸을 다시 돌 때만 붙이는 꼬리(`b`, `c` …)이고, 처음은 비운다.
- **판 사이:** 앞 판은 O_OUT에서 끝난다. 다음 판 전에 pode2를 손으로 P-1에 북쪽으로 옮겨 둔다(스크립트가 P-1을 시작 자세로 준다).

```bash
C=navfn; R=   # 다음 판에서는 이 줄만 바꾼다(예: C=rpp_lattice; R=). 12-10 저녁: C=mppi_navfn; R=; export WAIT_GO=1 BAG_COSTMAP=1
```

```bash
T=1210_${C}_a3$V$R
jlog "== START a3_$T $(date +%H:%M:%S) 실물 4칸 판 $C: pode2 몸 P-1, 카트 (0.859, 0.314), MPPI 블록 $V, 로봇 소스 $(ssh $P2 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT')"
export RUN_ID=$(date +%s%N); TAG=$T MPPI_A3=$V CELLS=$C WAIT_GO=${WAIT_GO:-0} BAG_COSTMAP=${BAG_COSTMAP:-0} $A3/results/2026-12-10/mppi_a3_real/scripts/run_a3.sh; echo "== A3_RUN_END rc=$? RUN_ID=$RUN_ID TAG=$T"
```

- 접촉이 보이면 그 터미널에서 Ctrl+C로 끊는다(정리 단계가 RPP로 되돌리고 내린다). 접촉은 다리 번호와 함께 알려 준다. 판정의 접촉은 이 값으로 센다.
- 한 구간이라도 SUCCEEDED가 아니거나, 칸 앞 파라미터 확인이 다르면 스크립트가 멈추고 정리한다. 다시 돌릴지는 사용자가 정한다.
- 기록:
  - 구간 · 파라미터 · 표식: `$A3/results/2026-12-10/mppi_a3_real/runs/`(`legs_<T>.csv`, `params_<T>.csv`).
  - 가져온 bag · CPU · launch 로그: `$A3/results/2026-12-10/mppi_a3_real/robot/`.

### 7.5.4 시작 판정 (판마다, 오늘 규칙)

- 스크립트가 launch마다 표식을 남긴다(`L` = navfn 또는 lattice):
  - `runs/launch_<T>_<L>.txt`: 이 판에서 새로 생긴 launch 로그의 경로다.
  - `runs/idle_<T>_<L>.txt`: IDLE을 본 시각이다.
- 같은 TAG의 표식이 이미 있으면 스크립트가 아무것도 띄우지 않고 멈춘다. 같은 칸을 다시 돌 때는 7.5.3의 `R`을 바꿔 새 TAG로 돌고, 7.5.4도 그 판 바로 뒤에 한 번 한다(`T`는 7.5.3에서 정한 값을 그대로 쓴다).
- 표식 첫 칸의 실행 번호가 이번 실행(7.5.3의 `RUN_ID`)과 같을 때만 판정한다.

```bash
R3=$A3/results/2026-12-10/mppi_a3_real/runs
mine() { [ -s "$1" ] && [ "$(cut -d' ' -f1 "$1")" = "${RUN_ID:?7.5.3의 RUN_ID가 없다}" ]; }
for L in navfn lattice; do
  if mine $R3/launch_${T}_$L.txt; then
    F=$(cut -d' ' -f2- $R3/launch_${T}_$L.txt); echo "$F"
    python3 $RB/tools/real_pode/start_judge.py "$F" --ns pode2 --slot P-1 | tee -a $OUT/judge.log; j=${PIPESTATUS[0]}
    i=1; mine $R3/idle_${T}_$L.txt && i=0
    jlog "== CELL a3_${T}_$L pode2 IDLE=$i JUDGE=$j"
  else
    echo "판 $T $L: 이번 실행에서 생긴 launch 로그 표식이 없다(그 계획기를 띄우지 않았거나, 거절 · start.sh 전 멈춤 · 가져오기 실패). $R3/run_$T.log를 보고, 띄웠으면 로봇 logs/에서 launch 로그를 찾아 손으로 판정한다"
  fi
done
```

### 7.5.5 [사용자 확인] pode2를 main `ab591b4f`로 되돌리기 (판을 다 돌았거나 그만둔 뒤)

```bash
{ pode_down $P2 \
  && [ "$(git -C $WT/rw-main rev-parse --short=8 HEAD)" = ab591b4f ] \
  && [ -z "$(git -C $WT/rw-main status --porcelain)" ] \
  && $WT/rw-main/tools/real_pode/deploy.sh $P2 \
  && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh $P2 "echo ab591b4f > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && ssh $P2 'S=~/nav2fleet_ws/install/pode_nav_config/share/pode_nav_config/params; rm -f $S/mppi_a3.yaml $S/lattice/diff_r005_res0025.json $S/lattice/diff_r005_res0025_config.json && { [ ! -d $S/lattice ] || rmdir $S/lattice; }' \
  && $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main; } || echo "멈춤: pode2 main 되돌리기가 한 단계에서 실패했다. 위 출력을 보고 처음부터 다시 한다(pode2는 아직 main이 아닐 수 있다)"
ssh $P2 'S=pode_nav_config/share/pode_nav_config/params; ls ~/nav2fleet_ws/src/pode/pode_nav_config/params/mppi_a3.yaml ~/nav2fleet_ws/install/$S/mppi_a3.yaml ~/nav2fleet_ws/install/$S/lattice 2>&1; grep -c "MPPI_A3\|PLANNER" ~/nav2fleet_real/start.sh'
```

- 확인할 출력: `판정: 스택 없음`, `같음: 로봇 소스 = ab591b4f`, `ls` 세 줄 모두 `No such file`, 마지막 수 `0`.
- `colcon build`는 소스에서 사라진 파일을 설치 폴더에서 지우지 않는다(12-10 라티스 되돌리기에서 `params/lattice` json 4개가 남았다). 그래서 `mppi_a3.yaml`과 r005 조각 설치본을 손으로 지운다.
- `pode_plan_keep`은 main 배포가 main 판으로 덮는다(keeper 판단 토픽이 없어진다).
- main `deploy.sh`는 `pode_delay_comp`를 보내지 않으므로 이 브랜치의 `pode_delay_comp` 소스 · 설치본은 남는다. main은 그것을 쓰지 않는다(12-03 G 묶음 뒤에도 옛 소스가 남아 있었다).
- 되돌리기: 없다(이것이 되돌리기다).

## 8. 하루 끝 확인

```bash
for r in pode2 pode1 pode3; do echo "== $r"; pode_ps ${SSH[$r]}; echo "$r pode_ps 끝 코드 $?"; done 2>&1 | tee -a $OUT/day.log
for r in pode2 pode1 pode3; do $RB/tools/real_pode/kit_check.sh ${SSH[$r]} $WT/rw-main; done 2>&1 | tee -a $OUT/day.log
EXTRA_PKGS=pode/pode_follow_wall $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main 2>&1 | tee -a $OUT/day.log
```

- 확인할 출력: 세 대 모두 `판정: 스택 없음`(pode1은 팀원 bringup이 다시 돌면 끝 코드 3과 그 목록), 네 `kit_check.sh` 모두 `같음: 로봇 소스 = ab591b4f`.
- 기록 `$OUT/judge.log` · `$OUT/day.log` · `$OUT/*.log`과 FollowWall `results/2026-12-04/fw_amcl_real/runs/`를 결과 브랜치에 올릴지 사용자에게 묻는다.
- 12-07 실행서 1.3절 ssh 설정 묶음을 지울지 사용자에게 묻는다.

## 9. 사용자가 정할 것

1. pode1: 팀원 bringup이 끝나기를 기다려 세 대(3.2절)로 할지, pode2 + pode3(3.3절)으로 할지. 기다리는 동안 FollowWall(5절)을 먼저 할지.
2. FollowWall 판 동안 pode1 · pode3을 어디에 둘지(5절 준비, 계획서에 없음).
3. 배포 넷: 5.2(pode2 → `d4974937`), 5.5(pode2 → `ab591b4f`), 6 · 7절(조건이 찬 뒤).
4. 5단계에서 맞는 자리 헛경보가 같은 로봇에서 되풀이되면 그 로봇만 `LOC_TRUST=0`으로 쓸지(`ab591b4f:docs/merge_2026-12-07.md` 151줄의 안).
5. FollowWall TAG 날짜: 지시대로 `1209_fw_*`로 적었다. 오늘 날짜 `1210`으로 바꾸려면 5.3절 TAG 여섯 개만 바꾼다. 판 스크립트는 TAG에 이름 글자(영문 · 숫자 · `_.-`)만 받고 날짜는 보지 않는다(`common.sh` 16 ~ 18줄). 같은 TAG의 기록이 이미 있으면 `up.sh` · `fleet.sh`가 멈춘다.
6. 60 s 안에 IDLE이 안 되는 로봇이 있으면 기다림을 늘려(터미널에 `IDLE_S=120`을 두고 `round5` · `swap1`을 다시) 할지.
7. FollowWall `runs/summary.jsonl`이 이미 있으면 옮길지(5절 준비).

## 10. 시험 (이 브랜치에서 돌린 것)

- `tools/test/test_stack_check.py`(19개): 가짜 `ps` · `readlink`(`/proc/<pid>/cwd`) · `kill` · `sleep`과 가짜 로봇 HOME으로 본다.
  - 아무것도 없음, pid 파일 없이 도는 launch 그룹, 옛 pid 파일(999), 맞는 pid 파일, 팀원 bringup만(끝 코드 3, ros2 daemon은 세지 않음), launch만 죽고 pid 파일 그룹에 자식이 남음(끝 코드 3).
  - 좀비 무시, bag 녹화기.
  - `stop`이 pid 파일이 놓친 그룹에 TERM · 남은 bag에 INT를 보내고 팀원 프로세스는 건드리지 않음, TERM 뒤에도 남으면 끝 코드 1, 아무것도 없으면 신호 없음.
  - 키트 폴더 밖에서 띄운 같은 launch와 키트 밖 bag 녹화는 끄지 않고 끝 코드 3, pid 파일 그룹에 키트 스크립트(`cmd_watchdog.py`)만 남으면 끝 코드 3, 재부팅 뒤 옛 pid 번호를 ROS와 무관한 데몬이 쓰면 옛 pid 파일일 뿐(끝 코드 0), pid 파일 그룹이 다른 폴더의 같은 launch면 `stop`이 로봇 `stop.sh`를 부르지 않음, 키트 밖 bag 녹화는 명령 줄 경로가 낯설어도 놓치지 않음.
  - 인자 오류 · 작업 폴더 없음은 끝 코드 2.
- `tools/test/test_start_judge.py`(19개): 가짜 launch 기록으로 본다.
  - G12 합격 · 실패 표지 · 스택 끝 · 줄 빠짐(판정 못 함) · 다른 로봇 줄 무시.
  - G11 맞는 자리 합격 · 헛경보 · 자리 밖 믿음 · 방향 360° 감김 · ANSI 색 코드.
  - 자리 바꿈 합격 · 틀린 자리로 다시 놓음 · 의심 없이 믿음 · 거절 · `START_POSE_RECOVERED` 빠짐, 인자 오류.
  - 순서: `startup succeeded`가 서버 확인 줄보다 먼저면 G12 불합격, 맞는 자리 판에서 뒤에 나온 자리 밖 믿음도 불합격, 자리 바꿈 판에서 다시 놓기가 의심보다 먼저이거나 `START_POSE_RECOVERED`가 믿음보다 먼저면 합격이 아님.
- 두 파일 38개 모두 통과(Windows Git Bash, 12-10 01:27).
- WSL(진짜 Linux `ps` · `/proc`)에서 같은 가짜 launch(`ros2 launch ./real_pode.launch.py`를 명령 줄에 둔 프로세스와 자식 하나)를 키트 폴더와 다른 폴더에서 하나씩 띄웠다. pid 파일을 옛 번호로 둔 채 `check`는 끝 코드 1(키트 폴더 그룹)과 다른 폴더 것을 "그 밖의 ROS 프로세스"로 냈다. `stop`은 키트 폴더 그룹에만 TERM을 보내 끝 코드 3이 됐고, 다른 폴더 것은 그대로 남았다.
- 저장소의 Gazebo G12 기록(`ab591b4f:results/2026-12-06/bt_start_order/wsl/*.log`, pode1)에 `start_judge.py`를 돌렸다.
  - `new_late`: G12 합격, 31.7 s.
  - `new_default`: G12 합격, 0.5 s.
  - `old_late`: G12 불합격, 표지 넷 각 1줄.
  - 세 기록 모두 시작 자리 확인이 꺼진 판이라 G11은 판정 못 함으로 나왔다(맞는 결과).
- 1.2절 블록과 4절 `swap1`을 이 문서에서 그대로 뽑아, 가짜 `ssh` · `scp` · `ros2`로 돌렸다(12-10 01:20).
  - 세 대 회차 둘(`round5 1` · `round5 2` 뒤 `down_all`): 끝 코드 0. `start.sh`에 넘어간 좌표는 pode2 0.12, pode1 0.38, pode3 0.64였다.
  - `judge_sum s5_n 1 2 3 -- ...`: 3회차 세 칸이 `없음`으로 나오고 끝 코드 1. `judge_sum s5_n 1 2 -- ...`는 `모두 합격`, 끝 코드 0.
  - 자리 바꿈 `swap1 pode3 P-2 1`: 시작 좌표 0.38로 띄우고 `judge_sum swap_s 1 -- pode3`가 `모두 합격`. 내리기가 실패하게 한 판은 `!!! pode3 내리기 확인 실패`와 끝 코드 1.
  - `pode_wait_idle`: 상태가 계속 LOCALIZING일 때 `IDLE_S=5`로 7 s 뒤 끝 코드 1.
  - `batt_ok`: 87.5 %는 끝 코드 0, 42 %와 읽지 못함은 끝 코드 1.
  - 같은 회차를 다시 돌 때(12-10 01:26): 1회차 전부 합격 뒤 다시 돈 시도에서 pode2가 IDLE 시간 초과(판정 줄은 합격)로 서면 `judge_sum`이 pode2 칸 `IDLE=1`, 나머지 두 칸 `없음`으로 끝 코드 1(앞 시도의 합격을 세지 않음). 다시 전부 합격하면 `모두 합격`. 자리 바꿈 판을 다시 돌다 기록 가져오기가 실패하면 `JUDGE=2`로 끝 코드 1.
  - (12-10 01:28) `START` 없이 `CELL` 줄만 있는 기록은 `없음`으로 끝 코드 1. `judge.log`를 쓸 수 없게 하면(같은 이름의 폴더) `round5` · `swap1`이 `!!! judge.log에 쓰지 못했다`로 서고 로봇을 띄우지 않았다.
- 로봇에서는 돌리지 않았다. 실물 `ps` 출력과 실물 launch 기록 줄은 내일 첫 `pode_ps` · 첫 판정에서 처음 확인된다.
- `tools/test/test_pode_down.sh`(8개, 12-10 오후): 1.2절 `pode_ps` · `pode_down`을 이 문서에서 그대로 뽑아 가짜 `ssh`로 본다. 바로 스택 없음 · 팀원 프로세스만 · ssh 실패 · 그룹 줄을 찍은 뒤 ssh 실패는 다시 보지 않고 그 끝 코드, 스택 돎 뒤 정리됨 · pid 파일 그룹이 9 s 뒤 끝남은 끝 코드 0, 30 s 넘게 남음은 약 30 s 뒤 끝 코드 3, 마지막 조회가 응답 없음은 30 s 무렵 끝 코드 124(늦은 0을 받지 않음). 고치기 전 함수에서는 새 경우가 모두 실패했다.

## 11. 바뀐 기록

- 2026-12-10 새벽(집 PC): 12-07 실행서를 바탕으로 새로 썼다.
  - 0.1절: PID 결함 고침(`stack_check.sh`, `pode_ps` · `pode_down`), 판정 스크립트(`start_judge.py`), IDLE 기다림에 걸린 시간 · 횟수 인자(기본 60 s 그대로).
  - 3절: 5단계 세 대 · 두 대.
  - 4절: 옛 10.2(자리 바꿈).
  - 3.1절: 옛 10.3(G12) 판정 기준.
  - 5절: 옛 3.3 · 5.3(TAG `1209_fw_*`, 띄우기 전 · 내린 뒤 `pode_ps`).
  - 6 · 7절: 자리표시.
- 2026-12-10 새벽(Codex 검토 뒤, 지적 14건 모두 확인):
  - `stack_check.sh`: 우리 것은 작업 폴더가 키트 폴더인 launch · bag 녹화만(팀원 것을 끄지 않음). pid 파일 그룹에 키트 · ROS 프로세스가 남으면 끝 코드 3(키트 스크립트만 남아도 "스택 없음"이 나오던 것).
  - `start_judge.py`: G12 줄 순서, 맞는 자리 판의 모든 믿음 자세, 자리 바꿈 판의 의심 → 다시 놓기 → 믿음 → `START_POSE_RECOVERED` 순서를 본다.
  - 실행서: `round5` · `judge_sum`을 1.2절로(3.3절만 쳐도 돈다), 회차 × 로봇 칸으로 세는 `judge_sum`, `swap1`이 내리기 실패에 선다, IDLE 기다림을 시간 제한으로, 줄자 전 `runs/` 만들기, FollowWall 터미널 2 묶음(스택 없음 → `up.sh` → IDLE → 배터리 판마다)과 `down.sh` 실패에도 `pode_ps`, 6판 TAG 확인, 짝 2개로 줄일 때는 사용자에게 묻기, FollowWall 준비에서 팀원 로봇을 내리지 않기.
- 2026-12-10 새벽(Codex 재검토 뒤, 지적 4건 모두 확인):
  - `stack_check.sh stop`: pid 파일 그룹이 살아 있는데 키트 폴더의 우리 launch가 아니면 로봇 `stop.sh`를 부르지 않는다(`stop.sh`는 명령 줄만 봐서 다른 폴더의 같은 launch에 TERM을 보낼 수 있었다).
  - `stack_check.sh`: 우리 것이 아닌 같은 launch · bag 녹화는 `OTHER_RE`와 상관없이 "그 밖의 ROS 프로세스"로 센다(명령 줄 경로가 낯선 키트 밖 녹화기만 돌 때 "스택 없음"이 나오던 것).
  - 실행서: 시도마다 `== START`, 로봇마다 `== CELL ... IDLE=<끝 코드> JUDGE=<끝 코드>`를 남기고, `judge_sum`은 마지막 시도의 칸만 IDLE · 판정 둘 다 0일 때 합격으로 센다(IDLE 시간 초과와 앞 시도의 합격을 합격으로 세던 것). 3.1절 표의 G11 기준도 판정 스크립트대로 "믿음 줄 모두"로 맞췄다.
- 2026-12-10 새벽(Codex 2차 재검토 뒤, 지적 2건 모두 확인): `judge_sum`은 그 이름의 `START` 줄이 있어야 칸을 센다. `round5` · `swap1`은 `judge.log`에 `START` · `CELL`을 쓰지 못하면 멈춘다(`jlog`).
- 2026-12-10 오후(학원, 사용자 지시): `pode_down`이 `stop.sh` · `bag_record.sh stop` 뒤 우리 그룹이 남았다고 나오면(끝 코드 1, 또는 pid 파일 그룹이 살아 있음) 신호를 더 보내지 않고 3 s마다 `pode_ps`로 최대 30 s 더 본 뒤, 그래도 남으면 실패한다. 4절 자리 바꿈 세 판 모두 pid 파일 그룹의 `joint_state_publisher`가 로봇 `stop.sh`의 20 s 대기를 넘겨 남았다가 곧 스스로 끝나, 내리기 확인이 실패로 서던 것이다. 로봇의 `stop.sh`는 바꾸지 않았다.
- 2026-12-10 오후(Codex 검토 뒤, 지적 3건 중 2건 고침): 그룹 줄은 끝 코드 3일 때만 본다(줄을 찍은 뒤 ssh가 끊겨도 기다리던 것). 다시 보는 조회는 남은 시간을 시간 제한으로 써서 모두 30 s 안에 끝낸다(마지막 조회가 최대 20 s 더 걸려 늦은 0을 받을 수 있던 것). 옛 pid 번호를 다른 프로세스가 다시 쓴 경우에도 기다리지만, 0은 다시 본 조회가 `스택 없음`일 때만 나오므로 고치지 않았다.
- 2026-12-10 오후(학원, 사용자 지시): 7.5절 MPPI A3 실물 판 실행 순서(배포 [사용자 확인] → 판 → main 되돌림 [사용자 확인]). V4s_two에서 A3가 통과일 때만 돈다.
- 2026-12-10 오후(Codex 재검토 뒤): 7.5.4는 스크립트가 남기는 표식(`launch_<TAG>.txt`, `idle_<TAG>.txt`)으로 판정한다. 이전 판의 기록이나, 첫 구간 기록 전에 멈춘 판을 잘못 세지 않게 했다.
- 2026-12-10 오후(Codex 2차 재검토 뒤): 7.5.4는 이번 실행(`A3T0`) 뒤에 생긴 표식만 센다. 스크립트는 IDLE을 보자마자 표식을 쓰고, 지난 launch 로그 조회가 실패하면 띄우지 않으며, 이 판에서 새로 가져온 로그만 표식에 적는다.
- 2026-12-10 오후(Codex 3차 검토 뒤, 사용자 결정 "세 개 고치고 끝"): 7.5.4는 시각 대신 실행 번호(`RUN_ID`)로 이번 실행의 표식을 가린다. 스크립트는 IDLE을 읽은 조회에서 바로 표식을 쓰고, launch 로그 가져오기가 성공했을 때만 표식에 적는다.
- 2026-12-10 저녁(사용자 지시): 7.5절을 MPPI(A3f · A3e) · 라티스 실물 4칸으로 바꿨다. 배포 신호 셋, 칸 조건, `CELLS`로 칸 고르기, launch마다 시작 판정, 되돌릴 때 r005 조각 설치본도 지운다.
- 2026-12-10 저녁(Codex 검토 뒤): 7.5.3은 칸(`C`) · 꼬리(`R`)를 따로 정하고 TAG를 스크립트에 넘긴다. 판 사이에 pode2를 P-1로 옮긴다. 되돌림의 설치본 지우기 실패가 체인을 멈춘다.
- 2026-12-10 저녁(사용자 결정 "A3f로 배포해"): 7.5절에 오늘 칸(NavFn 둘), 최종 규칙, 7.5.1b 배포 뒤 시작 판정(띄우기만)을 더했다.
- 2026-12-10 18:2x(사용자 결정): 칸 순서 mppi_navfn → rpp_navfn(칸마다 따로), 카트 신호 대기(`WAIT_GO=1`), costmap bag(`BAG_COSTMAP=1`), 정적 장애물 3개는 지도에 넣지 않음.
