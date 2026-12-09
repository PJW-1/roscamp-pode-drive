# 월 ~ 목(12-07 ~ 12-10) 실물 실행서 (학원 PC에서 붙여 넣는 명령)

> **12-10부터는 `docs/real_runbook_2026-12-10.md`를 쓴다.** 이 문서의 1.4절 상태 보기, 1.1절 `pode2_down`의 확인, 로봇 `stop.sh`는 `logs/launch.pid`만 믿는 결함이 있다(pid 파일이 없거나 옛것이면 돌던 launch를 놓친다). 새 문서 0.1절이 고친 방법이다.

- 학원 PC(192.168.0.252, Linux) 터미널에서 위에서부터 순서대로 붙여 넣는다. 판마다 **준비 → 명령 → 확인할 출력 → 되돌리기**다.
- 이 문서는 로봇을 만지지 않고 썼다. 명령은 가짜 실행으로만 확인했다(`robot_cpu_trim.sh` · `kit_check.sh`, 맨 끝 "시험"). 배포 · 판은 사용자가 말할 때만 한다.
- **12-05 Codex 검토 반영:** 바꾼 절은 1.1(`pode2_down` 함수), 1.5(멈춤 명령 순서와 시간 제한), 2 · 3.1 · 5.1 · 5.3(배포를 실패하면 서는 묶음으로), 3.2(revert 설명), 3.3(그만둘 때 · `up.sh` 설명), 4(줄자 묻는 때 · 확인 · 주행 묶음 분리 · 그만둘 때), 5.2(`<ORDER_TT74>` 약속 · 그만둘 때), 9(시험)다. 스크립트는 `robot_cpu_trim.sh`(jupyter 되돌리기, 스택 검사)와 `kit_check.sh`(`같음` 뜻 표시)다.
- **12-07 저녁 갱신(학원 1207 오후 세션):** 배포할 main을 `b5b850d8`에서 `ab591b4f`(12-07 1단계 병합 `97d5d189` + 구역 놓기 결함 고침 ①)로 바꿨다(2절 · 3.1 · 5.x의 `rw-main`, `SOURCE_COMMIT`, `kit_check.sh` 기대값). `ab591b4f`는 `origin/fix/zone-release-node-2026-12-07` 끝이고, main fast-forward는 사용자가 push한다(`git push origin ab591b4f:main`). main을 올리기 전에도 이 커밋으로 worktree를 만들 수 있다. 1단계 병합으로 기본값 둘이 바뀌었다(`loc_trust`, `eta_from_plan` 켬, `docs/STATUS.md` "12-07 바뀐 기본값"). 로봇 빌드 줄에 `source /opt/ros/jazzy/setup.bash &&`를 더했다(12-07 14시 배포 첫 시도가 이것 없이 실패, 실물 세션은 이미 이렇게 돌렸다).
- 로봇 주소와 자리, 디스커버리 서버는 팀 `test/it-1205`의 `tools/real_pode/integration_1205/README.md`와 같다.

| 로봇 | 주소 | 자리(v7, 북쪽) | 시작 좌표 |
|---|---|---|---|
| pode1 | 192.168.0.200 | P-2 | 0.38 0.10 1.5708 |
| pode2 | 192.168.0.201 | P-1 | 0.12 0.10 1.5708 |
| pode3 | 192.168.0.202 | P-3 | 0.64 0.10 1.5708 |

- 도메인 6(`tools/real_pode/net.sh`), 디스커버리 서버는 학원 PC `192.168.0.252:11811`(`net.sh` 기본값이라 `DISCOVERY_SERVER`를 따로 주지 않는다).

## 0. 이 실행서에서 정한 것

1. **날짜별 일:** 월 = main 3대 배포 · CPU 스크립트 보여 주기 · FollowWall amcl 판. 화 = TT-74 R1. 수 = TT-75 상자 판(Gazebo 통과일 때만) → TT-74 R2. 목 = 예비(판정 못 함 보충, 미룬 판)와 끝 확인. 까닭: TT-74 기준 문서가 R1을 화, R2를 수로 둔다. FollowWall 판은 배포 허락을 이미 받은 판이다(학원 보고 4절 3번).
2. **하루 안 배포 순서는 늘 main → FollowWall 시험 브랜치 → 청소 브랜치 → MPPI 묶음 → main**이다. 판을 건너뛰면 다음 묶음으로 바로 넘어간다. 바꾸는 로봇은 pode2 하나뿐이고 pode1 · pode3은 월 아침 main 배포 뒤 그대로 둔다.
3. **하루가 끝나면 pode2를 main으로 되돌린다.** 까닭: 다음 날 다른 사람(팀 통합 시험 등)이 써도 같은 코드여야 한다. 되돌릴 때 main의 `pode_follow_wall`도 손으로 보낸다(main `deploy.sh`는 그 패키지를 보내지 않아, 시험 브랜치 것이 로봇에 남는다).
4. **배포 확인은 새 스크립트 `tools/real_pode/kit_check.sh`로 한다.** 로봇 소스 전부와 키트 파일 전부를 저장소 HEAD와 md5 목록 하나로 견준다(FollowWall 판의 `up.sh` 확인과 같은 방법). `SOURCE_COMMIT`은 손으로 적는 표식이라(12-02 RL README 19줄) 그것만 믿지 않는다.
5. **`SSH_MUX=1`을 기본으로 쓴다.** 지원하는 도구는 그 이름으로 켠다: 새 `robot_cpu_trim.sh` · `kit_check.sh`(기본 1), `exp/cpu-trim-2026-12-04`의 `order_g.sh`(기본 0이라 명시). main의 `deploy.sh` · `start.sh` 원격 호출, FollowWall 판 스크립트(`common.sh` `rs`)에는 이 이름의 지원이 없다 [확정, grep: main `tools/`에 `SSH_MUX`가 없음]. 그래서 1.3절의 ssh 설정 묶음으로 모든 ssh · rsync가 접속 하나를 다시 쓰게 한다.
6. **CPU 줄이기는 보여 주기만 한다.** 적용(`apply`)은 사용자 결정 뒤에만이고, 적용한다면 FollowWall 판 앞이나 TT-74 판 앞뒤처럼 판 묶음 사이에만 한다. 한 판 묶음(예: TT-74 스택 넷)의 도중에 바꾸지 않는다. 까닭: 보드 CPU가 바뀌면 같은 묶음 안 비교가 섞인다.
7. FollowWall 판 TAG의 날짜를 `1204` → `1207`로 바꿨다. 나머지 명령과 판정은 계획서 그대로다.

## 0.1 자리표시 (판 전에 채운다)

| 자리표시 | 무엇 | 누가 |
|---|---|---|
| `<TT75_SHA>` | 청소 정적 장애물 고침 `feat/cleaner-static-v2-2026-12-05`의 끝 커밋 | 집 세션(Gazebo 판정 통과일 때만). **12-05 결과: 없음.** Gazebo 판정이 "판정 못 함"이다(V5 3/3 합격, V8b 여섯 시도 모두 끼임 없음으로 판 없음, V1 이후 돌리지 않음; `exp/cleaner-static-v2-gz-2026-12-05` `93eb22e2`의 `results/2026-12-05/cleaner_static_v2_gz/README.md`). 그래서 5.1절은 건너뛴다 |
| `<TT75_PLAN>` | 그 브랜치의 실물 상자 판 계획 · 판정 기준 문서 경로(상자 자리, 판 수, TAG) | 집 세션. **12-05 결과: 없음**(위 줄과 같은 까닭) |
| `0f9d82c9` | TT-74 MPPI 실물 묶음(기준 문서 7절 P1 · P2: main 위 G + 정착 v3 + `MPPI_G_REGEN`). **채움:** `0f9d82c9`(`fix/tt74-bundle-2026-12-06`, 12-06 N11: `7de67ae6` 위에 판 스크립트 고침(bag 없는 주문 줄은 판정 못 함, PC의 옛 launch 로그를 지우지 못하면 그 주문은 멈춤(끝 코드 3), 결과 폴더 `robot/`이 링크이거나 폴더가 아니면 띄우지 않음, 끊긴 구간의 운영자 메모 S2 · S4를 판정에 넘김, `DRY=1`이 관제 pid 파일을 지우지 않음)과 그 고침-검토 3회를 더함. `7de67ae6`와 로봇 · 관제 코드는 같고 `results/2026-12-08/tt74_real/`만 다르다 [확정: `git diff --name-only 7de67ae6 0f9d82c9`]. 판 스크립트 README는 `results/2026-12-08/tt74_real/README_prep.md` 8.2 · 8.3절. 그 전 `7de67ae6`: `exp/mppi-tt74-real-bundle-2026-12-05`. 12-05 오전 `836cce1a`에 12-05 오후 판 스크립트 고침(가드 확인 실패는 멈춤, 끊긴 구간의 bag 근거, `FROM_ORDER`, 판 도중 정착 확인, odom · map→odom 없음은 판정 못 함, launch 로그를 못 가져오면 멈춤)과 그 고침-검토 3회를 더함. `836cce1a`와 로봇 · 관제 코드는 같고 `results/2026-12-08/tt74_real/` 아래(`scripts/`와 `README_prep.md`)만 다르다. 결과와 남은 지적은 집 주말 종합 보고 6절 A1) | 주 세션 |
| `<RUN_TT74>` | R1 판 스크립트 경로(기준 7절 P3). **채움:** `$WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_r1.sh` | 주 세션 |
| `<ORDER_TT74>` | R2 주문 판 스크립트 경로(기준 7절 P5). **채움:** `$WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_order.sh` | 주 세션 |
| `<JUDGE_TT74>` | 분석 · 판정 스크립트 경로(기준 7절 P4). **채움:** `$WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_judge_all.sh`(`source /opt/ros/jazzy/setup.bash` 뒤 bash로 부른다) | 주 세션 |
| `<B>` | FollowWall 판 줄자 치우침(mm), 판 날 잰다 | 판 날 |
| `<VISION_STREAM_ON>` | 영상 송출을 켜는 명령(3.2절 짝 측정). 송출 명령은 비전 파트에게 받으면 채운다 | 비전 파트 |
| `<VISION_STREAM_OFF>` | 영상 송출을 끄는 명령(같은 곳). 위와 같다 | 비전 파트 |

## 1. 매일 아침 공통 준비

### 1.0 시작 자리와 켜는 순서 (이 절을 먼저 본다)

| 시작 자리 | 로봇 |
|---|---|
| P-1 | pode2 |
| P-2 | pode1 |
| P-3 | pode3 |

- **규칙: 로봇은 한 대씩 켜고, 앞 로봇이 IDLE이 된 뒤 다음 로봇을 켠다.** 켜는 순서는 P-1(pode2) → P-2(pode1) → P-3(pode3)이다. 세 대를 한꺼번에 켜지 않는다.
- IDLE 보는 법: 이 실행서 브랜치와 main에는 IDLE을 찍는 스크립트가 없다 [확정, `grep IDLE tools/real_pode/*.sh`에 나오는 줄 없음]. 로봇이 5 Hz로 보내는 `/<로봇>/state`의 `state` 필드를 본다(`tools/real_pode/README.md` 63줄의 `ros2 topic echo /pode1/state --qos-reliability best_effort --once --timeout 10`, 값 목록은 `interfaces/fleet_interfaces/msg/RobotState.msg`). 위치를 잡고 Nav2 액션 서버가 둘 다 보이면 `LOCALIZING`에서 `IDLE`로 바뀐다(`docs/Pode_계약.md` 142줄).
- 준비: 1.2절 디스커버리 서버가 떠 있고, 이 터미널에서 `SUPER=1 source $WT/rw-main/tools/real_pode/pc_env.sh`를 했다. 아래 함수를 터미널마다 붙여 넣는다.

```bash
pode_state() { timeout -k 2 15 ros2 topic echo /$1/state --qos-reliability best_effort --once --timeout 10 2> /dev/null | sed -n 's/^state: *//p'; }   # 로봇 이름 pode1 · pode2 · pode3
pode_wait_idle() {   # 2 s마다 최대 30번(약 60 s) 본다. IDLE이 아니면 끝 코드 1이라 `&&` 묶음이 거기서 선다
  for i in $(seq 30); do s=$(pode_state $1); echo "$1 state=${s:-응답 없음}"; [ "$s" = IDLE ] && return 0; sleep 2; done
  echo "!!! $1 이 IDLE이 되지 않았다. 다음 로봇을 켜지 않는다"; return 1
}
```

- 켜는 법(로봇마다 이 순서로, 앞 로봇이 끝난 뒤에만 다음 로봇): (1) 로봇을 자기 시작 자리에 놓는다. (2) 그 로봇의 스택을 띄운다(3.3 · 4 · 5절의 `start.sh` 또는 판 스크립트). (3) `pode_wait_idle <로봇>`이 `state=IDLE`을 찍을 때까지 기다린다. (4) 그 뒤에 다음 로봇으로 간다.
- 확인할 출력: `pode2 state=LOCALIZING`이 몇 번 나온 뒤 `pode2 state=IDLE`. 60 s가 지나도 `LOCALIZING` · `ERROR` · `응답 없음`이면 다음 로봇을 켜지 않고 그 로봇의 스택을 `pode2_down`(pode2일 때, 1.1절)이나 `stop.sh`로 내린다.
- 세 대 기동 스크립트 `robots.sh`(브랜치 `fix/robots-sh-overlap-2026-12-05`, `results/2026-12-03/real_transport_cleaner/scripts/robots.sh`)의 `start`는 세 대를 동시에 띄운다 [확정, 같은 파일 `each start_one`]. 이 규칙과 맞지 않으므로 이번 주에는 `robots.sh start`를 쓰지 않는다. 세 대를 함께 쓰는 판(10.1절)을 채울 때 한 대씩 · IDLE 기다리기로 고친 판을 쓴다.
- 이 실행서에서 스택을 띄우는 로봇은 pode2 하나뿐이다(3.3 · 4 · 5절). pode1 · pode3은 월 아침 배포 뒤 스택 없이 둔다. 둘을 더 켜야 하면 pode2가 IDLE인 것을 본 뒤 pode1, 그 다음 pode3 순서로 한 대씩 켠다.
- 스택이 없는 단계(3.1 배포, 3.2 CPU)에는 IDLE이 없으므로 전원도 한 대씩 켜고, 로봇마다 ssh가 응답하고 1.4절이 `스택 없음`을 찍은 뒤 다음 로봇을 켠다.

### 1.1 변수와 작업 폴더

준비: 새 bash 터미널. 아래 변수는 터미널마다 다시 붙여 넣는다.

```bash
PD=/home/ane/ros2camp/podedrive_ws/src/roscamp-pode-drive   # 학원 PC의 pode-drive 체크아웃(판 로그 경로로 확인한 자리)
WT=/home/ane/ros2camp/wt
P1=pinky@192.168.0.200; P2=pinky@192.168.0.201; P3=pinky@192.168.0.202
RB=$WT/rw-runbook   # 이 실행서 브랜치: kit_check.sh, robot_cpu_trim.sh
# pode2 스택 · bag 내리기와 내려갔는지 확인. 판을 그만두는 모든 길과 main 되돌리기 앞에서 쓴다(관제는 따로 Ctrl+C)
pode2_down() {
  timeout -k 5 40 ssh -o ConnectTimeout=5 $P2 'cd ~/nav2fleet_real && ./stop.sh; ./bag_record.sh stop' \
    || echo "!!! stop.sh · bag 종료가 끝 코드 0이 아니다. 아래 확인을 본다"
  timeout -k 2 15 ssh -o ConnectTimeout=5 $P2 'cd ~/nav2fleet_real || exit 3
    if { [ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null; } \
      || pgrep -f "[r]os2 launch|[r]eal_pode.launch.py|[r]os2 bag" > /dev/null; then echo "!!! 아직 돈다: 로봇을 만지지 않는다"; exit 1; fi
    echo "내려감: launch · bag 없음"' || { echo "!!! 내려갔는지 확인하지 못했다(ssh 실패나 아직 돎). 로봇을 들어 올리고 전원을 끈다"; return 1; }
}
```

`pode2_down`이 `내려감`을 찍고 끝 코드 0이어야 내려간 것이다(아직 돌거나 확인하지 못하면 끝 코드 1이라 `&&` 묶음이 거기서 선다). `!!!`가 나오면 한 번 더 치고, 그래도 같으면 로봇 전원을 끈다.

명령(월 아침 한 번, 브랜치마다 작업 폴더를 따로 둔다. 이미 있으면 건너뛴다):

```bash
git -C $PD fetch origin
# rw-main이 이미 있으면(12-07 낮 b5b850d8) 깨끗할 때만 옮기고, 없으면 새로 만든다
if [ -d $WT/rw-main ]; then [ -z "$(git -C $WT/rw-main status --porcelain)" ] && git -C $WT/rw-main checkout --detach ab591b4f || echo "멈춤: rw-main이 깨끗하지 않다"; else git -C $PD worktree add --detach $WT/rw-main ab591b4f; fi
git -C $PD worktree add --detach $RB origin/docs/real-week-runbook-2026-12-07
ls $WT/fw-amcl-real > /dev/null && git -C $WT/fw-amcl-real rev-parse --short HEAD   # FollowWall 판 작업 폴더(12-04에 준비)
```

확인할 출력: `rw-main`의 `git -C $WT/rw-main rev-parse --short HEAD`가 `ab591b4f`, `fw-amcl-real`이 `d4974937`, `git -C <폴더> status --porcelain`이 빈 줄.

되돌리기: `git -C $PD worktree remove $WT/rw-main`(판이 모두 끝난 뒤).

### 1.2 디스커버리 서버

```bash
ss -lun | grep ':11811 ' || bash $WT/rw-main/tools/real_pode/discovery_server.sh   # 없을 때만, 이 터미널을 판 내내 둔다
```

확인할 출력: `ss` 한 줄(UDP 11811). 12-04 저녁에 켜 둔 서버(`fast-discovery-server -i 0 -p 11811`)가 그대로면 새로 띄우지 않는다.

되돌리기: 서버 터미널에서 Ctrl+C(`kill` 하나로는 서버가 남을 수 있다, `discovery_server.sh` 머리말).

### 1.3 ssh 접속 하나 쓰기 (`SSH_MUX=1`을 지원하지 않는 도구용)

준비: 사용자 결정. 학원 PC `~/.ssh/config` 끝에 묶음 하나를 더한다.

```bash
grep -q 'real_week_runbook' ~/.ssh/config 2> /dev/null || cat >> ~/.ssh/config <<'EOF'
# >>> real_week_runbook 2026-12-07 (지울 때 이 묶음만 지운다)
Host 192.168.0.200 192.168.0.201 192.168.0.202
  ControlMaster auto
  ControlPath ~/.ssh/cm-%C
  ControlPersist 10m
# <<< real_week_runbook
EOF
ssh $P2 true && ssh -O check $P2
```

확인할 출력: `Master running (pid=...)`. 그 뒤 `deploy.sh` · `rsync` · FollowWall 판 스크립트의 ssh가 이 접속을 다시 쓴다(새 로그인 세션이 열리지 않는다, cpu-trim README 5절).

되돌리기:

```bash
for R in $P1 $P2 $P3; do ssh -O exit $R 2> /dev/null; done
sed -i '/# >>> real_week_runbook/,/# <<< real_week_runbook/d' ~/.ssh/config
```

### 1.4 로봇 상태 보기 (판마다 앞에)

```bash
for R in $P1 $P2 $P3; do echo "== $R"; ssh -o ConnectTimeout=5 $R 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT 2>/dev/null; vcgencmd get_throttled; vcgencmd measure_temp; cd ~/nav2fleet_real && ([ -s logs/launch.pid ] && pgrep -g "$(cat logs/launch.pid)" > /dev/null && echo "스택 돎" || echo "스택 없음")'; done
```

확인할 출력: 로봇마다 `throttled=0x0`(지금 비트 0 ~ 3 꺼짐), 온도 70 °C 아래, "스택 없음". 배터리는 스택을 띄운 뒤 `ros2 topic echo /pode2/battery/percent --once`(0 ~ 100 단위, 12-02 README)로 본다.

### 1.5 멈춤 명령 (판 전에 터미널 둘에 미리 쳐 두고 Enter만)

```bash
SUPER=1 source $WT/rw-main/tools/real_pode/pc_env.sh
timeout -k 2 5 ros2 topic pub --once /pode2/cmd_vel geometry_msgs/msg/Twist "{}"   # 1 바퀴 멈춤
pode2_down                                                                         # 2 스택 · bag 내림과 확인(1.1절)
timeout -k 2 5 ros2 service call /pode2/navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"   # 3 goal 취소(스택이 아직 응답할 때만 뜻이 있다)
```

- 세 줄은 서로 이어 붙이지 않는다. 한 줄이 실패하거나 응답이 없어도(`timeout`이 5 s 뒤 끊는다) 다음 줄이 돈다.
- 순서를 바꾼 까닭: 응답이 없는 ROS 서비스 호출이 앞에 있으면 바퀴 멈춤과 `stop.sh`에 닿지 못한다. 바퀴 멈춤과 `stop.sh`(ssh)가 먼저고, goal 취소는 스택이 아직 살아 있을 때의 보조다(`stop.sh` 뒤에는 서비스가 없어 5 s 뒤 끊긴다). 관제가 떠 있으면 관제 터미널에서 Ctrl+C로 끈다.
- 그래도 움직이면 로봇을 들어 올리고 전원을 끈다.

## 2. 배포 공통 절차 (모든 묶음에 같다)

`<SRC>`는 보낼 작업 폴더, `<R>`은 로봇, `<SHA>`는 그 폴더의 HEAD다.

1. 준비: 로봇 스택이 없는지 본다(1.4절). 배포 전 표식을 적어 둔다: `ssh <R> 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT'`.
2. 명령:

```bash
{ [ -z "$(git -C <SRC> status --porcelain)" ] \
  && <SRC>/tools/real_pode/deploy.sh <R> \
  && ssh <R> 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh <R> "echo $(git -C <SRC> rev-parse --short HEAD) > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh <R> <SRC>; } || echo "멈춤: <R> 배포 · 빌드 · 확인 중 한 단계가 실패했다. 위 출력에서 어디인지 보고 처음부터 다시 한다"
```

   - 한 묶음이다: 앞 단계가 끝 코드 0이 아니면 뒤 단계(특히 `SOURCE_COMMIT` 쓰기)는 돌지 않는다. 첫 줄은 작업 폴더가 깨끗한지(`deploy.sh`는 커밋된 HEAD만 보낸다) 본다. `set -e`를 쓰지 않은 까닭: `|| echo`가 붙으면 `( set -e; ... )` 안에서도 `set -e`가 꺼져 앞 단계 실패로 멈추지 않는다.
   - `SOURCE_COMMIT`은 `colcon build`가 끝 코드 0일 때만 쓴다.
   - `kit_check.sh`의 `같음`은 로봇 **소스 파일** 내용이 HEAD와 같다는 뜻뿐이다. 빌드 · 설치물이 새것이라는 뜻이 아니다. 그래서 빌드의 끝 코드는 위 묶음의 `colcon build` 단계가 따로 막는다.
3. 확인할 출력: `deploy.sh`가 `HEAD <SHA> -> <R>`과 `복사 끝`, `colcon build`가 `Summary: N packages finished`이고 `failed` 없음, `kit_check.sh`가 `같음: 로봇 소스 = <SHA>`(끝 코드 0), `멈춤:`이 없음.
   - C++ 빌드가 시험 쪽에서 막히면 `ssh <R> 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build --cmake-args -DBUILD_TESTING=OFF'`(`docs/STATUS.md` "실물 쪽 주의").
   - `kit_check.sh`가 `다름`이면 판을 돌지 않는다. 배포 · 빌드를 다시 한다.
4. 되돌리기: 앞 묶음의 작업 폴더로 같은 절차를 다시 한다. 하루 끝 되돌리기는 5.3절이다.

## 3. 월 12-07

### 3.1 main(`ab591b4f`) 3대 배포

- 사용자 결정 거리 4번(pode2가 `ae89155d` + G 묶음 `1f7cf743`인 것을 main으로 맞출지)에 "맞춘다"로 답했다는 전제다. 아니면 이 절을 건너뛴다.
- 준비: 세 대 전원은 **한 대씩** 켠다(1.0절 순서 pode2 → pode1 → pode3, 로봇마다 ssh 응답과 1.4절 `스택 없음`을 본 뒤 다음 로봇), 1.1 ~ 1.4절. 배포 전 표식을 적는다.

```bash
for R in $P1 $P2 $P3; do echo "== $R $(ssh $R 'cat ~/nav2fleet_ws/src/SOURCE_COMMIT 2>/dev/null')"; done | tee -a ~/real_week_1207.log
```

- 명령(로봇마다 2절. 한 대씩 끝까지 하고 다음 대로):

```bash
ok=1
for R in $P1 $P2 $P3; do
  { [ "$(git -C $WT/rw-main rev-parse --short=8 HEAD)" = ab591b4f ] \
    && [ -z "$(git -C $WT/rw-main status --porcelain)" ] \
    && $WT/rw-main/tools/real_pode/deploy.sh $R \
    && ssh $R 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
    && ssh $R "echo ab591b4f > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
    && $RB/tools/real_pode/kit_check.sh $R $WT/rw-main; } || { echo "멈춤: $R (이 로봇의 배포 · 빌드 · 확인이 실패했다. 다음 로봇으로 가지 않는다)"; ok=0; break; }
done
# pode2(청소 로봇)에는 main의 pode_follow_wall도 손으로 보낸다(main deploy.sh 목록 밖). 위 반복이 모두 끝났을 때만
if [ $ok = 1 ]; then
  { rsync -a --no-times --checksum --delete $WT/rw-main/pode/pode_follow_wall/ $P2:~/nav2fleet_ws/src/pode/pode_follow_wall/ \
    && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build --packages-select pode_follow_wall' \
    && EXTRA_PKGS=pode/pode_follow_wall $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main; } || echo "멈춤: pode2 pode_follow_wall 손 복사 · 빌드 · 확인"
else
  echo "멈춤: 위 반복이 실패해 pode2 손 복사를 하지 않았다"
fi
```

- 확인할 출력: `kit_check.sh` 네 번(로봇 셋과 pode2 `EXTRA_PKGS`) 모두 `같음: 로봇 소스 = ab591b4f`. pode2에 G 묶음의 `pode_delay_comp`가 남아 있어도 main `start.sh`에는 `MPPI_G`가 없어 불러오지 않는다.
- 되돌리기: 적어 둔 커밋(pode2는 `1f7cf743`, pode1 · pode3은 적은 값)의 작업 폴더를 만들어 2절을 다시 한다.

### 3.2 로봇 CPU 줄이기: 보여 주기만

- 후보와 근거는 `exp/cpu-trim-2026-12-04`의 `results/2026-12-04/cpu_trim/README.md` 6절이다: `jupyter-notebook` 서비스(부팅 직후 15 %, 뒤에 4 ~ 5 %), 데스크톱(`graphical.target`: gdm 로그인 화면 · `gnome-shell` 3 ~ 8 % · 멈춘 `plymouthd` 3.5 %). 둘 다 ROS 그래프와 무관하다. `joint_state_publisher`(16 ~ 18 %)는 제조사 launch를 고쳐야 해서 이 스크립트에 넣지 않았다.
- 준비: 스택 없음(1.4절).
- 명령:

```bash
for R in $P1 $P2 $P3; do SSH_MUX=1 $RB/tools/real_pode/robot_cpu_trim.sh $R | tee -a ~/real_week_1207.log; done
```

- 확인할 출력(로봇마다): 지금 상태 여섯 줄(`jupyter_enabled=` · `jupyter_active=` · `default_target=` · `display_manager_active=` · `gnome_shell_procs=` · `plymouthd_procs=`), apply가 칠 명령 셋(`sudo -n systemctl disable --now jupyter.service`, `sudo -n systemctl set-default multi-user.target`, `sudo -n systemctl stop display-manager.service`), 마지막 줄 `보여 주기만 했다: 로봇을 바꾸지 않았다`.
- **영상 송출 켬 / 끔 짝(월 CPU 실행):** 로봇마다 영상 송출을 켠 채 60 s, 끈 채 60 s 동안 보드 CPU를 잰다. 위 `robot_cpu_trim.sh`는 서비스 상태와 프로세스 수만 보여 주고 CPU 사용률은 재지 않으므로 [확정, 12-06 Codex 검토], 재는 것은 `tools/real_pode/cpu_log.py`(1 s 간격, `--duration 60`)다. 이 파일은 배포에 들어가지 않으므로 ssh 표준 입력으로 보내 돌린다(로봇에 파일을 남기지 않고, CSV만 `~/nav2fleet_real/logs/`에 남는다). 로봇은 한 대씩(1.0절 순서) 끝낸 뒤 다음 대로 간다. 송출 명령은 비전 파트에게 받으면 채운다(자리표시 `<VISION_STREAM_ON>` · `<VISION_STREAM_OFF>`, 0.1절). 송출이 실제로 켜지고 꺼졌는지 보는 법도 비전 파트에게 함께 받는다.
  - 이름 붙이기: 측정마다 기록에 `== CPU_RUN <로봇> 송출=켬` 또는 `송출=끔` 줄을 찍고, 로봇의 CSV 이름 끝을 `_stream_on` · `_stream_off`로 한다(예: `logs/cpu_pode2_stream_on.csv`). 송출 명령이 실패하면(끝 코드 0이 아님) `&&` 때문에 그 측정은 표식도 기록도 남지 않는다. 짝이 하나라도 빠지면 그 로봇의 비교는 판정 못 함으로 적는다.

```bash
# cpu_pair_one <ssh 대상> <로봇 이름> <켬|끔> <on|off>: 송출 명령이 성공한 뒤에만 부른다(아래 && 묶음)
cpu_pair_one() {
  local f=logs/cpu_$2_stream_$4.csv
  echo "== CPU_RUN $2 송출=$3 $(date +%H:%M:%S)" | tee -a ~/real_week_1207.log
  timeout -k 5 90 ssh $1 "cd ~/nav2fleet_real && python3 - --out $f --interval 1 --duration 60" < $RB/tools/real_pode/cpu_log.py     || { echo "!!! $2 송출=$3 CPU 기록 실패" | tee -a ~/real_week_1207.log; return 1; }
  ssh $1 "cat ~/nav2fleet_real/$f" | python3 -c 'import csv, sys, statistics as s
v = [float(r["cpu_pct"]) for r in csv.DictReader(sys.stdin) if r["kind"] == "board" and r["cpu_pct"]]
print("board 평균 %.1f %% 표본 %d" % (s.mean(v), len(v)) if v else "!!! board 표본 없음")' | sed "s/^/   $2 송출=$3 /" | tee -a ~/real_week_1207.log
}
R=$P2; N=pode2   # 한 대씩. 다음 로봇은 R · N만 바꿔(P-2 = $P1 · pode1, P-3 = $P3 · pode3) 같은 두 측정을 한다
<VISION_STREAM_ON> && sleep 10 && cpu_pair_one $R $N 켬 on     # 송출 명령은 비전 파트에게 받으면 채운다. 10 s는 송출이 자리 잡을 시간
<VISION_STREAM_OFF> && sleep 10 && cpu_pair_one $R $N 끔 off   # 같은 곳
```

  - 확인할 출력: 로봇마다 `== CPU_RUN <로봇> 송출=켬` 줄과 `<로봇> 송출=켬 board 평균 NN.N % 표본 60` 근처(59 ~ 61), 같은 두 줄이 `송출=끔`으로 한 번 더. `!!!`가 나오거나 표본이 50 밑이면 그 측정은 판정 못 함으로 적는다. `<VISION_STREAM_ON>` · `<VISION_STREAM_OFF>`가 채워지기 전에는 이 묶음을 치지 않는다(채우지 않은 채 치면 bash가 `<`를 입력 넘김으로 읽어 오류로 서고, `&&` 때문에 측정은 돌지 않는다).
  - 스택 없는 단계라 `cpu_log.py`가 `no process matches component_container yet; still logging`을 찍는다. 보드 전체 CPU(`kind=board`)는 그대로 남으므로 무시한다.
- **적용(사용자 결정 뒤에만, 판 묶음 사이에만, 0절 6번):**

```bash
SSH_MUX=1 $RB/tools/real_pode/robot_cpu_trim.sh $P2 apply
```

  - 확인할 출력: `바꾸기 전 상태`(로봇 `~/nav2fleet_real/logs/cpu_trim_before.txt`), `+` 명령 셋, `바꾼 뒤 상태`에서 `jupyter_active=inactive`, `default_target=multi-user.target`, `display_manager_active=inactive`.
  - 끝 코드: 0 끝남, 1 바꾸지 않음 또는 실패, 3 바꾸기는 끝났는데 마지막 상태 조회가 실패(ssh 실패나 systemctl 조회 오류, 인자 없이 다시 불러 상태를 본다). apply 도중 명령 하나가 실패하면 상태 파일대로 되돌리고 1로 끝난다. 출력에 `되돌리기 명령 실패:` 줄이 있으면 그 명령이 실패했다는 뜻일 뿐이고 그 항목은 이미 저장 상태일 수도 있다. 인자 없이 다시 불러 지금 상태를 보고 정한다. 로봇에 이미 있는 상태 파일이 비었거나 깨졌거나(NUL 바이트 포함) 그 자리가 보통 파일이 아니면(디렉터리 · 심볼릭 링크) apply · revert 모두 아무것도 바꾸지 않는다(그 파일을 손으로 보고 정한다).
  - 스택이 돌면 거절한다(끝 코드 1). sudo가 비밀번호를 물으면 아무것도 바꾸지 않고 끝난다. 그때는 `ssh -t $P2 'sudo -v'`로 한 번 인증한 뒤 다시 친다.
- 되돌리기: `SSH_MUX=1 $RB/tools/real_pode/robot_cpu_trim.sh $P2 revert`. 저장한 파일대로 `set-default`, jupyter는 저장한 켜짐(enabled | disabled)과 돎(active | inactive)을 따로 되살림, `display-manager`도 저장값대로 시작 · 정지. 로봇의 상태 파일이 없거나 비었거나 깨졌으면 거절한다(끝 코드 1, 파일이 없을 때 12-04 상태로 되돌리려면 `REVERT_ASSUME_1204=1`). 한 명령이 실패해도 나머지를 마저 하고 실패한 명령을 `되돌리기 명령 실패:` 줄로 모두 찍는다(그 항목은 이미 저장값일 수도 있으니 인자 없이 다시 불러 상태를 본다). 모든 명령이 성공했을 때만 끝에 상태 파일을 `logs/cpu_trim_reverted_<시각>.txt`로 옮긴다(하나라도 실패하면 `cpu_trim_before.txt`를 그대로 둔다).

### 3.3 FollowWall amcl 판 (pode2, 계획서 `exp/real-follow-wall-amcl-2026-12-04` `d4974937` `docs/real_follow_wall_amcl_plan_2026-12-04.md` 그대로)

- **배포하면 pode2의 `MPPI_G=1` 경로가 사라진다**(시험 브랜치는 main + 명령 유실 병합 + c2c4이고 G 묶음이 없다. 학원 보고 5절, `git diff --stat 1f7cf743 d4974937`의 `start.sh` · `nav2.launch.py`). 3.1절 뒤라 이미 사라진 상태다.
- 무엇을 보나: 청소 로봇 AMCL만 `transform_tolerance` 1.0 → 0.3, `update_min_d` 0.15 → 0.05(c2c4 보고서 11.8.17의 `amcl`). 판정 기준은 계획서 5절이고 판 전에 커밋돼 있다. 결과를 본 뒤 고치지 않는다.

**준비 (계획서 4절 체크리스트, 순서대로)**

1. 줄자 확인(다른 모든 것보다 먼저, 사용자와 함께). pode2를 북쪽 벽과 나란히 놓고, Nav2 없이 정지 상태로 띄운다. 몸 옆과 벽의 틈을 줄자로 2, 3, 4, 6 cm에 맞추고 자리마다 잰다.

```bash
cd $WT/fw-amcl-real
ssh $P2 'cd ~/nav2fleet_real && ./start.sh pode2 <놓은 x> <놓은 y> 1.5708'   # 정지 상태로만 쓴다(goal을 보내지 않는다)
SUPER=1 NAV2FLEET_WS_SETUP=$HOME/gg_build/fw-amcl-real/install/setup.bash source tools/real_pode/pc_env.sh
pode_wait_idle pode2   # 1.0절: IDLE이 된 뒤에 줄자를 잰다
for cm in 2 3 4 6; do read -p "틈을 ${cm} cm에 맞춘 뒤 Enter"; for side in 90 270; do
  python3 results/2026-11-26/analysis/wall_front.py --ns pode2 --scans 50 --front $side --width 15 --label gap_${cm}_f${side} --out results/2026-12-04/fw_amcl_real/runs/tape.jsonl; done; done
pode2_down   # 스택을 내리고 `내려감`을 확인한다(줄자 잴 때 중간에 그만둬도 이것부터)
```

   - 셈: `line_perp_m`이 0.1 m 근처인 쪽(`--front 90`이나 `270`)의 값으로 치우침 = `line_perp_m` − (줄자 틈 + 몸 반폭 0.056 m). 2 · 3 · 4 cm 평균이 `<B>`(mm)다. 6 cm는 기울기 참고 값이다.
   - **가기 · 멈추기: 2 · 3 · 4 cm 세 자리 모두 \|치우침\| ≤ 5 mm면 판을 돈다. 하나라도 넘으면 판을 돌지 않고 사용자에게 알린다.**
2. 이 브랜치를 pode2에 배포한다(2절, `<SRC>` = `$WT/fw-amcl-real`). 이 브랜치의 `deploy.sh`는 `pode_follow_wall`을 보낸다. 끝나면 `ssh $P2 'source ~/nav2fleet_real/env.sh > /dev/null 2>&1 && ros2 pkg prefix pode_follow_wall'`이 경로를 내야 한다. 자동 업데이트 타이머가 꺼졌는지 본다: `ssh $P2 'systemctl is-enabled apt-daily.timer apt-daily-upgrade.timer'` → 둘 다 `disabled`.
3. PC 작업공간 `~/gg_build/fw-amcl-real`은 12-04에 빌드해 두었다(12개 패키지, 학원 보고 5절). 계획서의 `--packages-select`만으로는 `fake_robots`가 실패해 `--packages-up-to`로 빌드한 것이다. 다시 빌드할 일이 없으면 건너뛴다.
4. 디스커버리 서버(1.2절).
5. 배터리: `SUPER=1 source tools/real_pode/pc_env.sh; ros2 topic echo /pode2/battery/percent --once`(스택이 뜬 뒤). 50 % 밑이면 판을 돌지 않는다(계획서 3.4절).

**명령 (판 하나, 터미널 셋, 작업 폴더 `$WT/fw-amcl-real`)**

```bash
bash results/2026-12-04/fw_amcl_real/scripts/board.sh                          # 1: 판 스위치(STOP으로 시작)
TAG=1207_fw_off1 AMCL=0 bash results/2026-12-04/fw_amcl_real/scripts/up.sh     # 2: 로봇 올림(P-1에 손으로 놓은 뒤)
pode_wait_idle pode2                                                           # 2: IDLE을 본 뒤에 관제를 띄운다(1.0절, 1.5절처럼 pc_env.sh를 한 터미널에서)
TAG=1207_fw_off1 bash results/2026-12-04/fw_amcl_real/scripts/fleet.sh         # 3: 관제
# 터미널 1에 r → 줄 14개, 가장자리 4다리, 집 → CLEAN_LAPS_END 뒤 터미널 3 Ctrl+C
TAG=1207_fw_off1 bash results/2026-12-04/fw_amcl_real/scripts/down.sh          # 2: 로봇 내림, 기록 가져오기
python3 results/2026-12-04/fw_amcl_real/scripts/summarize.py run 1207_fw_off1 off --tape-bias-mm <B> --contact <사용자가 본 접촉 수>
```

- 판 순서(짝 3개, ABBA): `1207_fw_off1`(AMCL=0) → `1207_fw_on1`(1) → `1207_fw_on2`(1) → `1207_fw_off2`(0) → `1207_fw_off3`(0) → `1207_fw_on3`(1). 켬 판의 `summarize.py run`은 `on`. 시간이 모자라면 짝 2개(앞 넷)까지만 돌고 판 수가 적다고 적는다.
- 판마다 사용자에게 접촉 여부를 묻고 `runs/run_<TAG>.log`에 한 줄 적은 뒤 그 수를 `--contact`에 넣는다.
- 판정: 마지막에 `python3 results/2026-12-04/fw_amcl_real/scripts/summarize.py judge`.
- 한 판 약 10분, 6판 약 1시간 [추측, 계획서 3.3절].

**확인할 출력**

- `up.sh`: `== <TAG> 올림: pode2 CLEANER=1 AMCL=<0|1> (로봇 소스 = PC HEAD d4974937, 목록 md5 ...)`, `amcl transform_tolerance <1.0|0.3>, update_min_d <0.15|0.05>, controller_plugins [... FollowWall ...]`, `== 올림 끝. 주행 전이다`. 로봇 소스가 HEAD와 다르면 `멈춤:`으로 끝나고 아무것도 켜지 않는다. AMCL 값이 다르면 그때는 이미 판 bag · CPU 기록 · launch가 켜져 있다(`up.sh`는 소스 비교 뒤 그것들을 먼저 켜고 AMCL 값을 마지막에 검사한다 [확정, `git show origin/exp/real-follow-wall-amcl-2026-12-04:results/2026-12-04/fw_amcl_real/scripts/up.sh`: "기록 켜기" 구역 뒤에 "띄운 값이 이 판의 것인가" 구역이 있고, 그 구역의 실패 `die`가 `down.sh`를 가리킨다]). `멈춤:`과 함께 `down.sh`로 내리라는 줄이 나오면 `TAG=<TAG> bash results/2026-12-04/fw_amcl_real/scripts/down.sh`로 내린다.
- 관제: `CLEAN_LAP_DONE`(`skipped []`), 가장자리 다리 4개, `CLEAN_EDGE_DONE`, `CLEAN_LAPS_END`.
- `summarize.py judge`: 켬 판마다 기준 2(가장자리 틈 2 ~ 4 cm 비율 ≥ 90 %, 측정 비율 ≥ 80 %), 3(먼 줄 보정 ≤ 5 %), 4(제자리 돌기 다리 최대 ≤ 3 s), 1(`CLEAN_STUCK` 켬 ≤ 끔), 바퀴 끝, 5(접촉 0, 모든 판), T(TF 외삽 켬 ≤ 끔), B(보드 평균 ≤ 90 %, 쓰로틀 비트 없음), M(주기 놓침 0). 모두 채우면 "실물 판에서 후보가 기준을 채움".

**멈추는 규칙(계획서 3.4절):** 닿을 것 같으면 사용자가 판 스위치 `s`(STOP). 그 판은 접촉으로 센다. 접촉이 한 번이라도 나면 남은 판을 모두 그만두고 보고한다. `CLEAN_STUCK`이 5번 넘게 되풀이되면 STOP 후 그 판을 끝낸다(실패로 셈).

**판을 도중에 그만둘 때(접촉 · STOP · `멈춤:` · Ctrl+C 모두):** 순서는 (1) 관제 터미널(3) Ctrl+C로 관제를 끈다. (2) 터미널 2에서 `TAG=<TAG> bash results/2026-12-04/fw_amcl_real/scripts/down.sh`(스택 · CPU 기록 · bag을 내리고 기록을 가져온다). 그 판 TAG가 아직 없으면(up.sh 앞에서 멈춤) `pode2_down`. (3) `pode2_down`이나 `down.sh` 끝에서 `내려감` 또는 `남은 프로세스: 0`을 확인한다. (4) 그 뒤에 5.3절로 간다. 내리기 전에 되돌리기(배포)를 하지 않는다.

**되돌리기:** 판이 끝나면(또는 그만두면) 위 순서로 먼저 내린 뒤, 그날 다음 묶음이 없으므로 5.3절대로 pode2를 main으로 되돌린다(0절 2 · 3번). 가짜 실행은 `bash results/2026-12-04/fw_amcl_real/dryrun/fake_run.sh $HOME/gg_build/fw-amcl-real/install/setup.bash`(로봇 없이 명령만 본다).

### 3.4 월 끝: pode2를 main으로

5.3절과 같다.

## 4. 화 12-08: TT-74 R1 (`oe3`)

- 기준: `docs/tt74_real_criteria_2026-12-07.md`(브랜치 `docs/tt74-real-criteria-2026-12-07`). 판 조건 · 판 수 · 판정 · 버릴 구간은 그 문서 2 ~ 6절을 그대로 따른다. 이 절은 명령만 적는다.
- **전제:** 사용자 결정 거리 15 · 16번에 "두 후보를 실물에 올린다"로 답했다. `0f9d82c9`가 채워졌고 그 커밋에 `results/2026-12-08/tt74_real/scripts/`가 있다(기준 7절 P1 ~ P5). 하나라도 없으면 이 절을 돌지 않는다.

**준비**

```bash
git -C $PD fetch origin && git -C $PD worktree add --detach $WT/rw-mppi 0f9d82c9
```

- 2절로 pode2에 배포한다(`<SRC>` = `$WT/rw-mppi`). 묶음 `deploy.sh` 목록에 `pode/pode_delay_comp`가 있어야 한다: `git -C $WT/rw-mppi show HEAD:tools/real_pode/deploy.sh | grep pode_delay_comp`.
- 확인할 출력: `kit_check.sh`가 `같음: 로봇 소스 = 0f9d82c9`. `ssh $P2 'source ~/nav2fleet_real/env.sh > /dev/null 2>&1 && ros2 pkg prefix pode_delay_comp'`가 경로를 낸다.
- RViz: `$WT/rw-mppi/tools/real_pode/rviz_pc.sh pode2`. 전체 창에 `plan_kept`를 더하는 `RVIZ_MPPI=1`은 `exp/mppi-0b6-2026-12-03`의 `rviz_pc.sh`에만 있고 정착 묶음에는 없다 [확정, `git grep`]. `0f9d82c9`에 들어 있으면 붙인다.
- 1.5절 멈춤 명령을 터미널 둘에 쳐 둔다. 로봇을 P-1에 북쪽으로 놓는다. 온도 70 °C 아래.
- 줄자: O_OUT (0.18, 0.62) 바닥 십자를 붙여 둔다(스택 끝 확인, 기준 5절 D2).

**명령 (스택 넷, 이 순서)**

```bash
cd $WT/rw-mppi
for S in A1 B1 B2 A2; do
  read -p "스택 $S: 로봇을 P-1에 북쪽으로 놓고 배터리 50 % 이상을 본 뒤 Enter"
  STACK=$S TAG=1208_r1_$S SSH_MUX=1 bash $WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_r1.sh || { echo "멈춤: 스택 $S. 스택 · bag을 내리고 확인한다"; pode2_down; break; }
done
```

- 스택을 띄우는 로봇은 pode2 하나뿐이다. 스택이 뜬 뒤 `pc_env.sh`를 한 다른 터미널에서 `pode_wait_idle pode2`가 `state=IDLE`을 찍는지 본다(1.0절). IDLE이 아니면 그 스택을 돌지 않는다. pode1 · pode3은 켜지 않는다.
- 짝마다 스크립트가 운영자 메모를 묻는다(S2 접촉 · S4 개입 · D1 위치 깨짐 · D4 외부 원인). **외부 원인(사람 · 물체가 로봇 길에 들어옴, 같은 구역에서 다른 로봇이 움직임) 때문에 멈춘 것은 개입(S4)으로 적지 말고 D4로 적는다.** 그 구간에 접촉이 있었으면 D4와 함께 S2도 적는다(D4로 버린 구간의 접촉도 안전 판정에 센다, 기준 5절). 다만 후보가 닿을 듯해서 사람이 멈췄으면 D4가 아니라 S4이고 후보의 실패로 센다(기준 4.1절 S4 · 5절 "버리지 않는 것").
- 줄자 값(기준 5절 D2): 스크립트가 마지막 구간 뒤, 스택을 내리기 전에 O_OUT 십자 대비 로봇 중심 x y(cm)를 묻는다. 같은 순간의 `amcl_pose`와 견주기 위해서다. 스택이 내려간 뒤에는 묻지 않는다.
- **판을 도중에 그만둘 때(접촉 · 멈춤 · Ctrl+C):** 반복을 끊고 바로 `pode2_down`(스택 · bag 내림, 1.1절)을 친다. 관제가 있으면 그 터미널에서 Ctrl+C. `내려감: launch · bag 없음`을 확인하기 전에는 로봇을 만지지 않고 다음 스택이나 배포로 가지 않는다. 스크립트가 실패로 끝났을 때도 위 반복이 `pode2_down`을 친다(이미 내려갔어도 해롭지 않다).
- 스택 켜는 법(스크립트가 하는 일, 기준 2.2절): A = `MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN=0 ./start.sh pode2 0.12 0.10 1.5708`, B = 같고 `MPPI_G_REGEN=1`. bag = `BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start pode2 <TAG>`.
- 스크립트가 없을 때 손으로 하는 명령(스택이 뜬 뒤, `SUPER=1 source tools/real_pode/pc_env.sh`). **묶음 둘이다.** 확인 묶음이 `세 값 맞음`을 찍을 때만 주행 묶음을 친다.

확인 묶음(스택 `S`를 적고 붙여 넣는다. 값이 기준 2.2절과 다르면 `멈춤:`을 찍고 `OK22=0`으로 둔다):

```bash
S=A1   # A1 · A2 · B1 · B2 가운데 지금 스택
case $S in A*) W=False;; B*) W=True;; esac   # 기준 2.2절: A는 regen 끔, B는 켬
chk() { v=$(timeout 20 ros2 param get /pode2/controller_server "$1" 2>&1 | sed -n 's/^.*value is: //p')
  echo "$1: ${v:-읽지 못함}"; [ "$v" = "$2" ] || { echo "멈춤: $1 = ${v:-읽지 못함}, 바라는 값 $2"; return 1; }; }
if chk FollowPathMPPI_G.delay_comp_settle_enabled True && chk FollowPathMPPI_G.regenerate_noises $W \
   && chk FollowPathMPPI.regenerate_noises $W; then OK22=1; echo "세 값 맞음"
else OK22=0; echo "멈춤: 세 값이 기준 2.2절과 다르다. 주행 묶음을 치지 않고 pode2_down으로 내린다"; fi
```

세 값이 기준 2.2절과 같을 때만(`세 값 맞음`) 다음 묶음을 친다. 주행 묶음은 `OK22`가 1이 아니면 `멈춤:`을 찍고 아무것도 보내지 않는다.

주행 묶음:

```bash
if [ "${OK22:-0}" = 1 ]; then
  ros2 topic pub --once -w 1 --keep-alive 3 --qos-durability transient_local --qos-reliability reliable /pode2/controller_selector std_msgs/msg/String "{data: FollowPathMPPI_G}"
  timeout --foreground -s INT -k 10 120 ros2 action send_goal /pode2/navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 0.64, y: 0.24}, orientation: {z: -0.3384, w: 0.941}}}}"   # O_OUT → E-3
  timeout --foreground -s INT -k 10 120 ros2 action send_goal /pode2/navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 0.18, y: 0.62}, orientation: {z: 0.941, w: 0.3384}}}}"    # E-3 → O_OUT
  timeout -k 5 30 ros2 service call /pode2/lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 1}"   # 내리기 전 PAUSE(요약 줄)
else
  echo "멈춤: 확인 묶음이 세 값 맞음을 찍지 않았다. 아무것도 보내지 않았다"
fi
```

**확인할 출력**

- 스택마다 파라미터: `delay_comp_settle_enabled` True(A · B), `FollowPathMPPI_G.regenerate_noises` · `FollowPathMPPI.regenerate_noises` A False · B True. 다르면 그 스택을 돌지 않는다(기준 2.2절).
- launch 로그: `real_pode: MPPI G settle on`(A · B), `real_pode: MPPI G regen on`(B만).
- 구간마다 고른 controller와 `compute_ms`가 맞물림(스크립트의 `selection_ok`).
- PAUSE 뒤 로그의 요약 줄 `delay_comp FollowPathMPPI_G: calls=.. predicted=.. unknown_cmd=..`, `delay_comp_settle FollowPathMPPI_G: handoffs=.. settles=.. timeouts=..`. `timeouts`가 `settles`의 절반을 넘으면 남은 스택을 돌지 않는다(기준 5절).
- 판정: `source /opt/ros/jazzy/setup.bash && bash $WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_judge_all.sh --r1 1208_r1_A1 1208_r1_B1 1208_r1_B2 1208_r1_A2`(다시 돌린 스택이 있으면 그 TAG(`_r` 붙음)도 `--r1` 뒤에 더한다. 결과는 `results/2026-12-08/tt74_real/analysis/`. `runs/` CSV의 `LINK_LOST` 행은 판정 도구가 bag에서 그 goal의 끝 상태(CANCELED · ABORTED)와 10 s 멈춤을 보고, 있으면 실패로 센다(기준 5절). 근거가 없으면 D5로 버리고 판정 못 함(6.4)이다. 그 끊긴 구간에 운영자 메모로 S2(접촉) · S4(판정 개입)를 적었으면 bag 근거가 없어도 실패로 센다(12-06 고침: 전에는 메모가 빠져 D5로 버려졌다). 분석이 `legs and bag goals do not line up`로 멈추면 그 스택의 CSV 구간과 bag goal 창이 맞지 않는다는 뜻이다(bag에서 goal status가 빠짐, CSV 상태와 bag 끝 상태가 다름, 창 끝 자세가 이웃 goal에 더 가까움 가운데 하나). 판정하지 말고 그 스택 bag을 손으로 본 뒤 사용자에게 묻는다 → 후보마다 안전 S1 ~ S4 · C1, 품질 W1 ~ W5, 판정(탈락 · 이김 · 판정 못 함).
- 어림: 배포 30 ~ 40분, 스택 넷 50 ~ 65분, 다시 돌기 여유 30분, main 되돌리기 20분(기준 8.1절).

**되돌리기:** 판 도중이면 1.5절(바퀴 멈춤 → `pode2_down` → goal 취소). 이어서 5.3절(main)로 가기 전에 `내려감`을 확인한다. 끝나면 5.3절(main).

## 5. 수 12-09

### 5.1 TT-75 청소 상자 판 (Gazebo 판정 통과일 때만)

- **12-05 집 결과로는 이 절을 건너뛴다**(Gazebo 판정 못 함, 1절 자리표시 표 `<TT75_SHA>` 줄). 아래는 판정이 통과로 바뀌었을 때를 위해 남긴다.
- **조건:** 집 세션의 `feat/cleaner-static-v2-2026-12-05`가 Gazebo 판정을 **통과**했고, 끝 커밋 `<TT75_SHA>`와 실물 판 계획 `<TT75_PLAN>`이 있다. 미달 · 판정 못 함이거나 둘 가운데 하나라도 없으면 이 절을 건너뛰고 5.2절로 간다. 앞 판(`feat/cleaner-static-obstacle-2026-12-03` `f24ce4bf`)은 Gazebo G5 3판 모두 불합격이라 실물에 올리지 않았다(`results/2026-12-04/cleaner_static/README.md` 0절).
- 준비:

```bash
git -C $PD fetch origin && git -C $PD worktree add --detach $WT/rw-tt75 <TT75_SHA>
git -C $WT/rw-tt75 show HEAD:tools/real_pode/deploy.sh | grep -c pode_follow_wall   # 0이면 아래 손 보내기가 필요하다
```

- 명령(2절 + `pode_follow_wall` 손 보내기. 앞 판의 `deploy.sh`는 그 패키지를 보내지 않았고, `STATIC_WATCH=1`은 로봇에 `pode_follow_wall` 메시지가 없으면 끝 코드 2로 거절한다):

```bash
{ pode2_down \
  && [ -z "$(git -C $WT/rw-tt75 status --porcelain)" ] \
  && $WT/rw-tt75/tools/real_pode/deploy.sh $P2 \
  && rsync -a --no-times --checksum --delete $WT/rw-tt75/pode/pode_follow_wall/ $P2:~/nav2fleet_ws/src/pode/pode_follow_wall/ \
  && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh $P2 "echo $(git -C $WT/rw-tt75 rev-parse --short HEAD) > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && EXTRA_PKGS=pode/pode_follow_wall $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-tt75 \
  && ssh $P2 'source ~/nav2fleet_real/env.sh > /dev/null 2>&1 && python3 -c "from pode_follow_wall.msg import StaticWatch; print(\"StaticWatch ok\")"'; } || echo "멈춤: TT-75 배포 · 빌드 · 확인이 한 단계에서 실패했다. 판을 돌지 않는다. 위 출력을 보고 처음부터 다시 한다"
```

- 앞 판(5.1절 앞의 MPPI나 FollowWall)이 남긴 스택이 없어야 하므로 첫 단계가 `pode2_down`이다. 한 묶음이라 빌드가 실패하면 `SOURCE_COMMIT`을 쓰지 않는다. `kit_check.sh`의 `같음`은 소스 파일만 견준 것이고, 빌드는 `colcon build` 단계의 끝 코드로 막는다.
- 확인할 출력: `내려감`, `kit_check.sh` `같음`, `StaticWatch ok`, `멈춤:` 없음.
- 판(`<TT75_PLAN>`의 상자 자리 · 판 수 · TAG를 따른다). 로봇 쪽은 앞 판과 같은 꼴이다:

```bash
ssh $P2 'cd ~/nav2fleet_real && CLEANER=1 ./bag_record.sh start pode2 <TAG> && CLEANER=1 STATIC_WATCH=1 ./start.sh pode2 0.12 0.10 1.5708'
ssh $P2 'grep -m1 "static_watch on" "$(ls -t ~/nav2fleet_real/logs/launch_*.log | head -1)"'
```

  - IDLE 확인: `pode_wait_idle pode2`(1.0절)가 `state=IDLE`을 찍은 뒤에 관제를 띄운다. pode2 하나만 켠다.
  - 확인할 출력: `real_pode: static_watch on, pode_fsm reads FollowWall/static_watch`. 없으면 감지가 꺼진 채라 판을 돌지 않는다.
  - 관제는 `<TT75_PLAN>`의 설정 파일로 띄운다(앞 판은 `clean_static_obstacle` 기본 끔, 청소 혼자 · `clean_max_laps: 1`).
- **판을 도중에 그만둘 때(접촉 · STOP · 감지 이상 · Ctrl+C):** 관제 터미널 Ctrl+C → `pode2_down`(`./stop.sh; ./bag_record.sh stop`과 launch · bag 없음 확인, 1.1절) → `내려감`을 확인한 뒤에만 다음 배포(5.2절 MPPI나 5.3절)로 간다. 이 판의 bag은 `pode2_down` 뒤에야 닫히므로 닫기 전에는 복사하지 않는다.
- 되돌리기: 판이 끝나면 위와 같이 `pode2_down`으로 내린 뒤 다음 묶음(5.2절 MPPI)으로 간다. 그날 MPPI 판이 없으면 5.3절. `STATIC_WATCH`를 빼고 띄우면 감지는 꺼진다(기본 끔).

### 5.2 TT-74 R2 (`order`)와 R1 보충

- 스택을 띄우는 로봇은 pode2 하나뿐이고, 스택이 뜬 뒤 `pode_wait_idle pode2`로 IDLE을 본다(4절, 1.0절).
- 준비: 4절 준비와 같다(`$WT/rw-mppi`를 pode2에 다시 배포, `kit_check.sh` `같음`). 관제 PC 작업공간은 `0f9d82c9` 작업 폴더를 빌드한 것을 쓴다: `cd $WT/rw-mppi && colcon build --base-paths . --build-base ~/gg_build/rw-mppi/build --install-base ~/gg_build/rw-mppi/install --packages-up-to iponic_bringup`(관제 `pc.launch.py`와 그 의존 `fleet_manager` · `fake_robots`). 끝에 `failed`가 없어야 한다. 아래 명령은 `WS=$HOME/gg_build/rw-mppi`로 이 작업공간을 넘긴다(주지 않으면 `order_g.sh` 기본값 `~/gg_build/real-tc`, 12-03 작업공간을 쓴다). central 주문판이 비어 있어야 한다(학원 보고 4절 1 · 22번).
- **판 스크립트가 멈추는 자리(12-05 오후 고침, 집 주말 종합 보고 4절 11번과 6절 A1):**
  - 가드: 주문마다 `order_g.sh`가 로봇에 남은 가드(`logs/guard_*.pid`)를 묻고, 남았거나, 묻지 못했거나(ssh 실패), 로봇의 `logs`를 읽지 못하면 `멈춤:`을 찍고 띄우지 않는다. 그 멈춤이 나오면 연결을 확인하고 `ssh $P2 'cd ~/nav2fleet_real || exit 9; for f in logs/guard_*.pid; do [ -e "$f" ] || continue; p=$(cat "$f"); [ -n "$p" ] || { echo "읽지 못함 $f"; continue; }; kill -TERM -- -$p; sleep 2; if pgrep -g $p > /dev/null; then echo "남음 $p"; else rm -f "$f"; fi; done; set -- logs/guard_*.pid; if [ -e "$1" ]; then echo LEFT; elif [ -d logs ] && [ -r logs ]; then echo NONE; else echo ERR; fi'`를 친다. **마지막 줄이 `NONE`일 때만** 다시 부른다. `LEFT` · `ERR` · `남음` · `읽지 못함`이 나오거나 ssh가 실패하면(마지막 줄이 없음) 다시 부르지 않고 사용자에게 묻는다(남은 900 s 가드나 그 자식이 새 스택을 내릴 수 있다). 가드 멈춤은 그 주문을 띄우기 전에 나므로, 다시 부를 때는 `runs/run_<TAG>.log`의 마지막 `== 주문 N` 줄의 N을 `FROM_ORDER=N`으로, TAG는 `<TAG>_r`(이미 `_r` 판이면 `_r2`)로 한다. 이 멈춤 뒤에는 스크립트가 `FROM_ORDER`와 TAG를 찍지 않는다.
  - 정착: G 주문이 끝날 때마다 스크립트가 `robot/launch_<주문TAG>.log`의 정착 요약 줄을 읽는다. `timeouts`가 `settles`의 절반을 넘거나 줄을 읽지 못하면 `멈춤:`을 찍고 끝난다(마지막 주문 뒤에도). 위 반복이 `pode2_down`을 치고 남은 스택을 돌지 않는다(기준 5절, 두 후보 판정 못 함 6.5). G 주문에서 launch 로그를 가져오지 못하면(`!!! launch 로그를 가져오지 못했다`) 정착을 모르므로 같은 멈춤이 난다(RPP 주문은 정착 확인을 하지 않으므로 이 일로 멈추지 않는다). 그때는 로봇 `~/nav2fleet_real/logs/`에서 그 로그를 손으로 가져와 마지막 `delay_comp_settle FollowPathMPPI_G:` 줄을 본다. **`timeouts`가 `settles`의 절반 이하일 때만** 남은 주문을 `FROM_ORDER`(그 G 주문 다음 번호)와 `<TAG>_r`로 다시 부른다. 절반을 넘거나 줄이 없으면 스크립트의 정착 멈춤과 같이 남은 주문 · 남은 스택을 돌지 않는다(`pode2_down`). 정착 시간 초과로 멈췄을 때는 다시 부르지 않는다.
  - 옛 로그 지우기 실패(12-06 고침): 주문이 **끝난 뒤** 정리(PAUSE · 스택 내림 · bag 가져오기) 중에 `order_g.sh`가 PC 결과 폴더의 옛 `launch_<주문TAG>.log`를 지운다. 지우지 못하면 `!!! 멈춤: PC의 옛 launch 로그를 지우지 못했다(...) !!!`를 찍는다. 그 주문이 정상(0)이나 Ctrl+C(130)로 끝났으면 끝 코드가 3으로 바뀌고, 이미 1 · 4로 멈췄으면 그 코드 그대로다. 어느 쪽이든 `tt74_order.sh`는 `멈춤: 주문 N에서 판이 멈췄다`를 찍고 정착 확인 없이 끝나며(남은 주문 TAG · `FROM_ORDER`를 찍지 않는다), 판정 도구는 그 주문의 PC launch 로그를 읽지 않는다. 그 줄이 나오면 차례대로 한다:
    1. 결과 폴더(`$WT/rw-mppi/results/2026-12-08/tt74_real/robot/`)의 권한 · 소유자를 고친다. 그 주문은 이미 돌았고 bag도 있으므로 **다시 돌지 않는다**.
    2. 그 주문이 G 주문이면 건너뛴 정착 확인을 손으로 한다: `ssh $P2 'grep -a "delay_comp_settle FollowPathMPPI_G:" $(ls -t ~/nav2fleet_real/logs/launch_*.log | head -1) | tail -1'`. 줄이 없거나 `timeouts`가 `settles`의 절반을 넘으면 남은 주문 · 남은 스택을 돌지 않는다(위 정착 규칙과 같다, 두 후보 판정 못 함 6.5). RPP 주문이면 이 단계는 없다.
    3. 남은 주문이 있으면 **다음 번호부터** 돈다: `TAG=<지금 TAG>_r`(이미 `_r` 판이면 `_r2`), `FROM_ORDER=<멈춘 주문 번호 + 1>`. 마지막 주문이었으면 다시 부르지 않는다.
    4. 판정 도구는 이 주문을 아래 "멈춤으로 끝난 bag 있는 주문"대로 셀 수 있다. 결과 기록에 "옛 로그 지우기 실패로 멈춤, 50 ms 초과 아님"을 따로 적는다.
  - 결과 폴더가 링크일 때: `robot/`이 링크이거나 폴더가 아니면 `order_g.sh`가 로봇에 아무것도 보내지 않고 끝 코드 2로 끝난다(그 주문은 돌지 않았고 bag도 없다). `tt74_order.sh`는 이미 `orders_<TAG>.csv`에 그 주문 줄을 썼으므로 같은 TAG로는 다시 부를 수 없다(`orders_<TAG>.csv가 이미 있다`로 끝남). 링크를 지우고 진짜 폴더를 만든 뒤 `TAG=<지금 TAG>_r`(이미 `_r` 판이면 `_r2`), `FROM_ORDER=<그 주문 번호>`로 부른다(그 주문은 돌지 않았으므로 같은 번호부터). 판정에는 `--r2` 뒤에 새 TAG를 더한다. 그 주문 줄은 bag 없는 주문이라 판정 못 함으로 적힌다(정상).
  - 멈춤으로 끝난 bag 있는 주문: 판정 도구는 지금 `stopped=1`이고 bag이 있는 주문을 까닭과 상관없이 50 ms 초과 멈춤으로 보고, 그 후보에 G 주문 줄이 하나 이상 있으면 C1_r2를 실패로 센다(쓰로틀 · 감시 실패 · 연결 끊김 · 시작 확인 실패 · 끝 코드 3 · 4 포함, README_prep 8.3절 1번, 사용자 결정 거리). 그 후보에 G 주문 줄이 아직 없으면(예: A1 첫 RPP 주문에서 멈춤) C1_r2는 계산되지 않는다. 그런 주문이 나오면 `runs/run_<주문TAG>.log`의 `멈춤:` 줄로 까닭을 보고, 50 ms 초과가 아니면 결과 기록에 따로 적는다.
  - 다시 부르기: 주문 2 ~ 4 앞에서 그만뒀으면 스크립트가 찍은 대로 남은 주문만 돈다: `STACK=<S> TAG=1209_r2_<S>_r FROM_ORDER=<N> WS=$HOME/gg_build/rw-mppi SSH_MUX=1 OVER_SLOW_STOP=1 DOCK_STUB=1 bash $WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_order.sh`(N은 `멈춤:` 줄의 `FROM_ORDER=N`). ABBA 순서표의 N번부터 돌고 주문 TAG는 원래 번호를 쓴다(예 `1209_r2_A2_r_o3_RPP`). 판정에는 `--r2` 뒤에 `1209_r2_<S>_r`을 더한다. 이미 `_r` 판이면 스크립트가 찍은 대로 `_r2`를 쓴다. `_r2` 판에서 또 그만두면 스크립트가 "사용자에게 묻는다"를 찍는다(`tt74_judge_all.sh`의 이름 규칙이 `_r_r`을 읽지 못한다).
  - R2는 연결 끊김을 CSV 행으로 남기지 않는다. 주문 판 기록 `runs/run_<주문TAG>.log`에 `멈춤: 로봇 연결이 끊겼다`가 있으면 그 주문의 bag 끝 상태(CANCELED 등)와 멈춤을 손으로 보고, 실패면 판정 도구 결과와 따로 실패로 적는다. R1의 `LINK_LOST` 행은 판정 도구가 bag 근거로 처리한다(4절).
- 명령(스택 넷, 스택마다 주문 4건 = controller마다 2건 ABBA, 기준 2.4절과 0절 15번 ①):

```bash
cd $WT/rw-mppi
for S in A1 B1 B2 A2; do
  read -p "스택 $S: 로봇 P-1, 주문판 빔, 배터리 50 % 이상을 본 뒤 Enter"
  STACK=$S TAG=1209_r2_$S WS=$HOME/gg_build/rw-mppi SSH_MUX=1 OVER_SLOW_STOP=1 DOCK_STUB=1 bash $WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_order.sh || { echo "멈춤: 스택 $S. 관제를 Ctrl+C로 끄고 스택 · bag을 내린다"; pode2_down; break; }
done
```

  - 부르는 꼴과 스크립트가 하는 일(다른 트랙과 정한 약속): `STACK=<A1|B1|B2|A2> TAG=... bash tt74_order.sh`. 스크립트는 그 스택에서 주문 4건을 기준 2.4절 순서대로 돈다(A1 · B2는 RPP G G RPP, B1 · A2는 G RPP RPP G). 주문마다 스택을 새로 띄우고(`order_g.sh`), 로봇 쪽 주문 시간 제한 900 s(`ORDER_GUARD_S`)와 PC ping 감시(`LINK_WATCH=1`)를 켠다. 로봇이 P-1에 서면 운영자가 Ctrl+C로 그 주문을 끝내고, 스크립트가 묻는 결과(SHIPPED · P-1, 주문판 빔, 메모)에 답하면 다음 주문으로 간다. 스택 A는 `MPPI_G_SETTLE=1 MPPI_G_REGEN=0`, B는 `MPPI_G_SETTLE=1 MPPI_G_REGEN=1`을 스크립트가 넘긴다. 운영자는 이 값을 따로 주지 않는다. 위 반복이 스택마다 한 번씩 부른다.
  - `OVER_SLOW_STOP=1`은 50 ms 초과에 멈추는 기본값을 명시한 것이다(기준 0절 10번).
  - **판을 도중에 그만둘 때:** `tt74_order.sh`는 Ctrl+C를 "이 주문 끝"으로만 받고 판 전체를 끝내지 않는다. 그래서 (1) Ctrl+C로 지금 주문을 끝낸다(`order_g.sh`가 PAUSE · 스택 내림 · 가져오기를 한다). (2) 스크립트가 묻는 결과 · 메모에 답한다(접촉이면 S2). (3) 다음 주문 앞의 "주문 N을 시작할까"에 **n**으로 답한다. 스크립트가 `멈춤:`을 찍고 끝나며, 위 반복도 `pode2_down`을 치고 남은 스택을 돌지 않는다. (4) `내려감`을 확인한 뒤 5.3절. central 주문판에 남은 주문이 있으면 "주문판이 비었나"에 n으로 답해도 멈춘다. 남은 주문은 다음에 스크립트가 `멈춤:` 줄에 찍은 TAG(`..._r`, 이미 `_r` 판이면 `..._r2`)와 `FROM_ORDER=<N>`으로 돈다.
- 확인할 출력: 주문마다 SHIPPED와 P-1 도착, 후보 구간(E-1 → Q2, O_OUT → E-1)의 `compute_ms` 맞물림, 스택마다 요약 줄. 판정은 `bash $WT/rw-mppi/results/2026-12-08/tt74_real/scripts/tt74_judge_all.sh --r1 1208_r1_A1 1208_r1_B1 1208_r1_B2 1208_r1_A2 --r2 1209_r2_A1 1209_r2_B1 1209_r2_B2 1209_r2_A2`로 R1 · R2를 함께 낸다. **다시 돌거나 보충한 TAG(`_r`, `_r2` 붙음)는 빠짐없이 해당 `--r1` · `--r2` 뒤에 더한다**(예: R1 보충 `1208_r1_B1_r`, R2 남은 주문 `1209_r2_A2_r`). 빠뜨리면 그 구간이 판정에서 빠져 판 수가 모자란 "판정 못 함"이 나올 수 있다. 반대로 **실제로 돌지 않은 TAG는 넣지 않는다**(판을 도중에 그만둬 시작하지 않은 스택: `runs/orders_<TAG>.csv` · `legs_<TAG>.csv`가 없어 분석이 멈춘다). **bag 없는 주문(12-06 고침, 사용자 결정 ③):** 가드 멈춤처럼 주문을 띄우기 전에 멈춘 주문도 `orders_<TAG>.csv`에 줄이 남고 bag 폴더(`robot/<주문TAG>/`)는 없다. 판정 도구는 이제 멈추지 않고 그 주문을 성공으로도 실패로도 세지 않으며, `verdict.md`의 "판정 못 함 까닭"에 `bag 없는 주문 [...]`으로 적는다(다른 주문에서 본 실패가 있으면 그 후보는 그대로 탈락). 그 줄이 나오면 그 주문 TAG가 정말 띄우지 못한 것인지, bag을 PC로 가져오지 못한 것인지(`robot/<주문TAG>/` 폴더가 로봇에만 있는지) 본다. 가져오지 못했다면 가져온 뒤 판정을 다시 돌린다. 띄우지 못한 주문이면 판정 못 함이 맞다. 다만 그 주문의 `runs/run_<주문TAG>.log`에 `멈춤: MPPI 호출이 50 ms를 넘었다` 줄이 있거나 운영자 메모에 S2 · S4가 있으면 bag이 없어도 실패로 센다(기록된 사실, README_prep 8.3 남은 것: 결정 ③을 여기까지 넓힐지는 사용자 결정).
- R1이 "판정 못 함"(구간 모자람)이었으면 같은 날 모자란 스택만 4절 명령으로 보충한다(TAG에 `_r`).
- 되돌리기: 5.3절.

### 5.3 하루 끝: pode2를 main으로 되돌리기 (월 · 화 · 수 · 목 공통)

- 준비: 스택 없음(1.4절). CPU 줄이기를 적용했다면 되돌릴지 사용자에게 묻는다(되돌리지 않으면 그대로 둔다).
- 명령:

```bash
{ pode2_down \
  && [ "$(git -C $WT/rw-main rev-parse --short=8 HEAD)" = ab591b4f ] \
  && [ -z "$(git -C $WT/rw-main status --porcelain)" ] \
  && $WT/rw-main/tools/real_pode/deploy.sh $P2 \
  && rsync -a --no-times --checksum --delete $WT/rw-main/pode/pode_follow_wall/ $P2:~/nav2fleet_ws/src/pode/pode_follow_wall/ \
  && ssh $P2 'source /opt/ros/jazzy/setup.bash && cd ~/nav2fleet_ws && colcon build' \
  && ssh $P2 "echo ab591b4f > ~/nav2fleet_ws/src/SOURCE_COMMIT" \
  && $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main \
  && EXTRA_PKGS=pode/pode_follow_wall $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main; } || echo "멈춤: pode2 main 되돌리기가 한 단계에서 실패했다. 위 출력을 보고 처음부터 다시 한다(pode2는 아직 main이 아닐 수 있다)"
```

- 첫 단계 `pode2_down`이 스택 · bag이 내려갔음을 확인한 뒤에만 배포한다. 한 단계가 실패하면 뒤 단계(`SOURCE_COMMIT` 쓰기 포함)는 돌지 않는다(2절과 같은 묶음 꼴).
- 확인할 출력: `내려감`, 두 `kit_check.sh` 모두 `같음: 로봇 소스 = ab591b4f`. 로봇에 `pode_delay_comp`(MPPI 묶음)가 남지만 main `start.sh`는 불러오지 않는다(G 실물 계획 5.2절과 같은 판단).
- 되돌리기: 없다(이것이 되돌리기다).

## 6. 목 12-10: 예비와 끝 확인

- 앞 사흘에 "판정 못 함"이나 미룬 판이 있으면 0절 2번 순서대로 그 판만 돈다.
- 끝 확인(모든 판 뒤):

```bash
for R in $P1 $P2 $P3; do $RB/tools/real_pode/kit_check.sh $R $WT/rw-main; done
EXTRA_PKGS=pode/pode_follow_wall $RB/tools/real_pode/kit_check.sh $P2 $WT/rw-main
for R in $P1 $P2 $P3; do SSH_MUX=1 $RB/tools/real_pode/robot_cpu_trim.sh $R | head -7; done   # CPU 줄이기 상태 기록
```

- 확인할 출력: 세 대 모두 `같음: 로봇 소스 = ab591b4f`. CPU 줄이기 상태가 사용자가 정한 대로다.
- 1.3절 ssh 설정 묶음을 지울지 사용자에게 묻는다.

## 7. 하루 시간 어림

| 날 | 일 | 어림 |
|---|---|---|
| 월 | main 3대 배포 · 확인 | 40 ~ 60분 (한 대 배포 · 빌드 10 ~ 15분 [추측]) |
| 월 | CPU 보여 주기 | 5분 |
| 월 | FollowWall: 줄자 30분, 배포 20분, 6판 약 1시간, pode2 main 되돌리기 20분 | 약 2시간 10분 |
| 화 | TT-74 R1(기준 8.1절) | 약 2시간 30분 ~ 3시간 |
| 수 | TT-75(조건부, `<TT75_PLAN>`의 판 수에 따름) + MPPI 다시 배포 30분 + R2 약 50분 + main 되돌리기 20분 | TT-75 빼고 약 1시간 40분 |
| 목 | 예비 · 끝 확인 | 30분 ~ |

## 8. 사용자가 정할 것 (이 실행서가 묻는 것)

1. 3.1절: pode2를 main으로 맞출지(학원 보고 4절 4번). 이 실행서는 "맞춘다"를 전제로 썼다.
2. 3.2절: CPU 줄이기를 적용할지, 한다면 어느 로봇에 언제(판 묶음 사이).
3. 1.3절: 학원 PC `~/.ssh/config`에 접속 다시 쓰기 묶음을 더할지.
4. 4 · 5.2절: TT-74 두 후보를 실물에 올릴지(학원 보고 4절 15 · 16번).
5. 5.1절: TT-75가 Gazebo를 통과하면 수요일에 돌지, 목요일로 미룰지.

## 9. 시험 (이 브랜치에서 돌린 것)

- `tools/test/test_robot_cpu_trim.py`: `robot_cpu_trim.sh` · `kit_check.sh`의 `bash -n`, 가짜 ssh(셸 함수 `ssh`를 `export -f`로 바꿔 원격 명령을 가짜 로봇 HOME에서 돎)로 보여 주기(바꾸는 명령을 보내지 않음) · apply(상태 저장 뒤 셋을 끔) · 스택이 돌 때 거절(pid 파일 없이 launch 이름으로만 보일 때 포함) · 스택 검사 ssh 오류(255)에 멈춤 · sudo 비밀번호에 멈춤 · revert(jupyter enabled · active 네 조합) · 인자 오류(ssh 없이 끝 코드 2) · `SSH_MUX` 0 · 1 · 상태 파일이 비었거나 깨졌을 때 거절 · systemctl이 값을 찍고 오류로 끝날 때 거절 · apply 도중 실패 때 되돌림(되돌리기 실패 포함) · 마지막 조회 실패의 끝 코드 3 · 시작 잠금을 다른 프로세스가 쥘 때 거절, `kit_check.sh`의 같음 · 다름.

## 10. 아직 채우지 않은 절 (조건이 차면 채운다)

아래 넷은 내용이 아니라 자리다. 조건이 차기 전에는 판을 돌지 않는다.

### 10.1 청소 실물 절

- **채울 조건:** Gazebo G9와 G9b가 둘 다 통과했을 때.
- 채울 내용: 상자 판(상자 자리 · 판 수 · TAG), 양보 · 재개 확인(yield / resume), P-3 정지 로봇 확인(P-3에 서 있는 로봇을 청소 로봇이 피해 가는지).

### 10.2 위치 믿음 감시 · 시작 자리 복구 실물 확인

- **채울 조건:** Gazebo G11이 통과했을 때.
- 채울 내용: 위치 믿음 감시와 시작 자리 복구의 켬 · 끔 확인 명령, 확인할 출력, 되돌리기.

### 10.3 bt_navigator 시작 순서 실물 확인

- **채울 조건:** Gazebo G12가 통과했을 때.
- 채울 내용: 시작 순서 확인 명령(1.0절 `pode_wait_idle`과 맞춘다), 확인할 출력, 되돌리기.

### 10.4 트레이 기둥 라이다 거르개 확인

- **채울 조건:** N15가 준비됐을 때.
- 채울 내용: 거르개 켬 · 끔 확인 명령, 확인할 출력, 되돌리기.

## 11. 바뀐 기록

- 2026-12-06: 1.0절(시작 자리 표 P-1 = pode2 · P-2 = pode1 · P-3 = pode3, 한 대씩 켜고 앞 로봇이 IDLE이 된 뒤 다음 로봇, IDLE 확인 함수 `pode_wait_idle`)과 0.1절 자리표시 둘, 3.2절 영상 송출 켬 / 끔 짝 측정, 10절 자리 넷(청소 실물 · 위치 믿음 감시 · bt_navigator 시작 순서 · 트레이 기둥 라이다 거르개)을 더했다. 한 대씩 켜는 규칙에 맞춰 3.1 준비, 3.3 줄자 · 관제 앞, 4 · 5.1 · 5.2절에 IDLE 확인을 더했다. 나머지는 그대로다.
- 2026-12-06(Codex 검토 뒤): 3.2절 송출 켬 / 끔 짝 측정을 `robot_cpu_trim.sh` 대신 `cpu_log.py` 60 s 측정으로 바꾸고, 송출 명령이 성공했을 때만 표식과 측정을 남기게 했다(`&&`).
