# 12-04 실물 CPU 판 기록 (pode2)

계획은 `docs/cpu_trim_plan_2026-12-04.md`, 로봇 확인 목록은 `docs/robot_cpu_check_2026-12-04.md`다. 이 문서의 1 · 2절은 판을 돌리기 전에 커밋했다. 결과를 본 뒤 1 · 2절을 고치지 않는다.

## 1. 사용자 결정 (12-04 14시, 계획 7절의 답)

1. `OVER_SLOW_STOP=0`: 끝까지 돌고 초과 수를 센다. 50 ms 초과에 판을 멈추는 기준을 이 판들에서 푼 것이다. 쓰로틀 비트와 감시 무응답에는 그대로 멈춘다.
2. 조건마다 2판이다. 두 판 모두 기준 안이어야 그 조건을 "기준 안"으로 적는다.
3. pode2에 이 브랜치의 `tools/real_pode`를 배포한다. 바뀌는 로봇 파일은 `bag_record.sh` 하나이고 로봇 코드 묶음 `1f7cf743`은 그대로 둔다.
4. `CPU_LOG=0`을 쓴다(top은 남는다).
5. 5번 RPP 판을 돈다.
6. 주기 놓침 판정은 (나) `G`(5번은 RPP)가 모는 구간 창 안의 수로 한다. (가) 판 전체 수는 기록만 한다.
7. 로봇 쪽 후보(데스크톱 끄기, `joint_state_publisher` 빼기, 블루투스)는 이번에 바꾸지 않는다. 확인 목록 결과를 보고 사용자가 정한다.

## 2. 셈 방법 (판 전에 정함, 도구 `run_table.py`)

- `compute_ms`: 로봇 bag의 `/pode2/FollowPathMPPI_G/compute_ms`. `timing_report.py`와 같은 요약(nearest-rank)이다. 기준은 계획 3절 그대로다(p95 25 ms 이하, 50 ms 초과 0).
- 주기 놓침 (가): 그 판 launch 로그 전체의 "Control loop missed its desired rate" 줄 수.
- 주기 놓침 (나): 그 가운데 Nav2 goal 구간 창 안의 줄 수. 창은 로봇 bag의 `/pode2/plan` 수신 시각을 3 s 넘게 벌어지면 끊어 묶고 양 끝에 1 s를 더한 것이다. `G` 판과 RPP 판에 같은 방법을 쓴다(RPP에는 `compute_ms`가 없어 호출 시각으로 창을 잡을 수 없다). 판정은 계획 3절 그대로다: `G` 판의 수가 같은 조건 RPP 판(5번)보다 3번 넘게 많지 않다. 1 · 2번 판은 "견줄 RPP 없음"이다.
- 보드 CPU 평균 · p95: `top_avg.py`. 창은 run 로그의 "관제 시작"부터 Ctrl+C 1초 앞까지다.
- 몰림 초: 같은 창에서 top 한 칸의 `polkitd` %CPU가 5 이상인 초. 3 s 넘게 떨어지면 다른 몰림으로 센다. 그 초에 `sshd`가 CPU를 쓴 초 수도 적는다.
- 분기 A(계획 2절)의 "16 ~ 17 s 간격 몰림이 그대로"는 이렇게 본다: 1번 판의 관제 시작 ~ Ctrl+C 창에서 이웃한 몰림 사이 간격이 15 ~ 18 s인 것이 3개 이상이다.
- 판정은 반올림하지 않은 값으로 한다(`p95_ok` · `over_ok`). 표에는 소수 셋째 자리까지 적는다.
- top 칸의 시각은 로봇 시계, run 로그의 창은 PC 시계다. 판 전에 잰 두 시계의 차는 ssh 왕복 0.66 s 안에서 0.3 s 이하였다(둘 다 NTP 동기). 창 양 끝에서 top 한 칸이 들거나 빠질 수 있다. 자정을 넘는 판은 다루지 않는다.
- 도구 확인: 12-03 C1 · C2에 돌려 README 7절 값과 같았다(C1 호출 335, p95 26.36, 초과 1, 주기 놓침 (가) 10 · (나) 9, 몰림 6묶음 간격 16 · 17 · 16 · 17 · 16 s. C2 호출 330, p95 21.45, 초과 2, (가) 10).

## 3. 로봇 확인 목록 결과

12-04 14:30 ~ 14:37, 부팅 2분 뒤부터. 명령은 모두 읽기만 했다. 스택은 움직임 없이 두 번 띄웠다 내렸다(goal 없음). 원문은 `robot_check/`에 있다.
로봇에 깔린 코드는 묶음 `1f7cf743`과 같다(`tools/real_pode`의 `*.sh` · `*.py`와 `pode_fsm` · `pode_nav_config` · `pode_timing_shim` · `pode_delay_comp` 130개 파일 md5 같음, 다른 것 0).

| 절 | 결과 | 뜻 |
|---|---|---|
| 1 `python3` 정체 | 스택 없이 도는 것: `jupyter-notebook`(서비스 `jupyter.service`, 부팅 직후 15 %, 3분 뒤 4 ~ 5 %), `pinky-ble`의 `ble_server.py`(0.3 %), `battery_buzzer.py`(0.1 %), `unattended-upgrade-shutdown`(0.1 %). 스택을 띄우면 top에 `python3`로 보이는 것은 `cmd_watchdog.py`(그 칸 3.4 %, 띄운 뒤 21 s 평균 13 %)다 | 12-03 top의 `python3` 22 ~ 23 %는 `cmd_watchdog.py` + `cpu_log.py` + `jupyter-notebook`의 합으로 보인다([추측]. 12-03에는 명령줄을 남기지 않았다). `jupyter-notebook`은 판에 쓰지 않는 서비스다 |
| 2 launch 출처 · md5 | `bringup_robot.launch.xml`이 `upload_robot.launch.py`를 들이고 `bringup` · `battery_publisher`를 직접 띄운다. `joint_state_publisher`는 `upload_robot.launch.py`의 `jsp_node`다. md5: `upload_robot.launch.py`는 사본과 같다. `bringup_robot.launch.xml`(`aaa7b6be…`) · `bringup.py`(`a1ec3f6a…`) · `battery_publisher.py`(`2e9ad3ab…`)는 사본과 다르다. `~/pinky_pro`는 git 저장소가 아니다 | `joint_state_publisher`를 띄우는 자리는 확정이다. 사본과 다른 세 파일에 기댄 `docs/cpu_trim_usage_2026-12-04.md`의 [추측]은 올리지 못한다(로봇 파일 기준으로 다시 읽어야 한다) |
| 3 `/joint_states` | 낸 쪽: `joint_state_publisher`, `pinky_bringup`. 받는 쪽: `robot_state_publisher`, `joint_state_publisher` 둘뿐. 이름이 섞여 온다: `l_wheel_joint` · `r_wheel_joint` · `caster_rotate_joint` · `caster_wheel_joint`(6번 중 4번)과 `left_wheel_joint` · `right_wheel_joint`(2번). `robot_description`을 받는 것은 `joint_state_publisher`뿐 | 예상과 같다. `joint_state_publisher`를 꺼도 잃는 것은 바퀴 · 캐스터 링크 TF뿐이라는 판단의 전제가 맞다 |
| 4 TF | 5 s에 메시지 126개 가운데 빈 메시지 29개(약 5.8/s). 낸 쪽: `robot_state_publisher`, `pinky_bringup`, `amcl`. 바퀴 · 캐스터 링크 4개는 각 약 4 Hz | 빈 TF가 지금도 난다. 12-03 bag의 14.7/s보다 적다(주행 중이 아니다) |
| 5 부팅 · 데스크톱 · ssh | `graphical.target`. 세션은 gdm 로그인 화면(`greeter`, wayland)과 ssh뿐이고 자동 로그인된 바탕화면은 없다. `gnome-shell` 3 ~ 8 %, `plymouthd` 3.5 %(`plymouth-quit-wait.service`가 `activating`에 멈춰 부팅 화면이 끝나지 않았다). `bluetooth` 켜짐(`pinky-ble.service`가 쓴다). `UsePAM yes`. 12-03 C1 시각의 저널(`robot_check/journal_c1.txt`): PC(192.168.0.252)의 ssh 접속과 `systemd-logind` 새 세션이 20:14:28 · 28 · 44 · 45 · 15:01 · 02 · 18 · 18 · 34 · 35 · 51 · 52에 찍혔다(한 바퀴에 두 번) | 12-03 README 8절의 "감시 고리가 접속한 시각 자체는 기록하지 않았다"가 채워졌다: 몰림 초 6묶음이 모두 감시 고리의 ssh 접속 · 새 로그인 세션 시각이다([확정]). 접속이 50 ms 초과의 원인인지는 오늘 판으로 가린다 |

- 그 밖: `stop.sh`는 두 번 모두 "still alive after 20 s: joint_state_pub"로 끝났고, 그 프로세스는 30 s 안에 스스로 끝났다(남은 스택 프로세스 0 확인).
- 로봇 안에서 `--no-daemon`으로 친 `ros2` 조회는 노드 이름을 찾지 못해(구독자 0, 노드 목록 빔) 3 · 4절은 PC에서 다시 조회했다(`robot_check/pc_query.txt`).

## 4. 판별 표

(판마다 채운다)
