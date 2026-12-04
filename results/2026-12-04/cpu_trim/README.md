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
로봇에 깔린 코드는 묶음 `1f7cf743`과 같다(`tools/real_pode`의 `*.sh` · `*.py`와 `pode_fsm` · `pode_nav_config` · `pode_timing_shim` · `pode_delay_comp` 130개 파일 md5 같음, 다른 것 0. 판 전에 손으로 견준 결과이고 그 출력은 `robot_check/`에 남기지 않았다).

| 절 | 결과 | 뜻 |
|---|---|---|
| 1 `python3` 정체 | 스택 없이 도는 것: `jupyter-notebook`(서비스 `jupyter.service`, 부팅 직후 15 %, 3분 뒤 4 ~ 5 %), `pinky-ble`의 `ble_server.py`(0.3 %), `battery_buzzer.py`(0.1 %), `unattended-upgrade-shutdown`(0.1 %). 스택을 띄우면 top에 `python3`로 보이는 것은 `cmd_watchdog.py`(그 칸 3.4 %, 띄운 뒤 21 s 평균 13 %)다 | 12-03 top의 `python3` 22 ~ 23 %는 `cmd_watchdog.py` + `cpu_log.py` + `jupyter-notebook`의 합으로 보인다([추측]. 12-03에는 명령줄을 남기지 않았다). `jupyter-notebook`은 판에 쓰지 않는 서비스다 |
| 2 launch 출처 · md5 | `bringup_robot.launch.xml`이 `upload_robot.launch.py`를 들이고 `bringup` · `battery_publisher`를 직접 띄운다. `joint_state_publisher`는 `upload_robot.launch.py`의 `jsp_node`다. md5: `upload_robot.launch.py`는 사본과 같다. `bringup_robot.launch.xml`(`aaa7b6be…`) · `bringup.py`(`a1ec3f6a…`) · `battery_publisher.py`(`2e9ad3ab…`)는 사본과 다르다. `~/pinky_pro`는 git 저장소가 아니다 | `joint_state_publisher`를 띄우는 자리는 확정이다. 사본과 다른 세 파일에 기댄 `docs/cpu_trim_usage_2026-12-04.md`의 [추측]은 올리지 못한다(로봇 파일 기준으로 다시 읽어야 한다) |
| 3 `/joint_states` | 낸 쪽: `joint_state_publisher`, `pinky_bringup`. 받는 쪽: `robot_state_publisher`, `joint_state_publisher` 둘뿐. 이름이 섞여 온다: `l_wheel_joint` · `r_wheel_joint` · `caster_rotate_joint` · `caster_wheel_joint`(6번 중 4번)과 `left_wheel_joint` · `right_wheel_joint`(2번). `robot_description`을 받는 것은 `joint_state_publisher`뿐 | 예상과 같다. `joint_state_publisher`를 꺼도 잃는 것은 바퀴 · 캐스터 링크 TF뿐이라는 판단의 전제가 맞다 |
| 4 TF | 5 s에 메시지 126개 가운데 빈 메시지 29개(약 5.8/s). 낸 쪽: `robot_state_publisher`, `pinky_bringup`, `amcl`. 바퀴 · 캐스터 링크 4개는 각 약 4 Hz | 빈 TF가 지금도 난다. 12-03 bag의 14.7/s보다 적다(주행 중이 아니다) |
| 5 부팅 · 데스크톱 · ssh | `graphical.target`. 세션은 gdm 로그인 화면(`greeter`, wayland)과 ssh뿐이고 자동 로그인된 바탕화면은 없다. `gnome-shell` 3 ~ 8 %, `plymouthd` 3.5 %(`plymouth-quit-wait.service`가 `activating`에 멈춰 부팅 화면이 끝나지 않았다). `bluetooth` 켜짐(`pinky-ble.service`가 쓴다). `UsePAM yes`. 12-03 C1 시각의 저널(`robot_check/journal_c1.txt`): PC(192.168.0.252)의 ssh 접속과 `systemd-logind` 새 세션이 20:14:28 · 28 · 44 · 45 · 15:01 · 02 · 18 · 18 · 34 · 35 · 51 · 52에 찍혔다(한 바퀴에 두 번) | 12-03 README 8절의 "감시 고리가 접속한 시각 자체는 기록하지 않았다"가 채워졌다: 몰림 초 6묶음이 모두 PC에서 온 ssh 접속 · 새 로그인 세션 시각이다([확정]). 그 접속을 연 것이 감시 고리라는 것은 저널에 없고 스크립트에서 읽은 것이다([추측]: 판 도중에 주기로 ssh를 여는 것은 `health_watch`뿐이다). 접속이 50 ms 초과의 원인인지는 오늘 판으로 가린다 |

- 그 밖: `stop.sh`는 "still alive after 20 s: joint_state_pub"로 끝났다(`robot_check/with_stack.txt`에 한 번 남아 있다). 그 프로세스가 조금 뒤 스스로 끝나 스택 프로세스가 0이 된 것은 손으로 확인했고 출력은 남기지 않았다. 오늘 판에서도 판마다 같은 경고가 났고, 판마다 0을 확인한 뒤 다음 판을 시작했다.
- 로봇 안에서 `--no-daemon`으로 친 `ros2` 조회는 노드 이름을 찾지 못해(구독자 0, 노드 목록 빔) 3 · 4절은 PC에서 다시 조회했다(`robot_check/pc_query.txt`).

## 4. 판별 표

12-04 14:41 ~ 15:18, pode2 한 대, 주문 한 건(`real_one_order_pode2.yaml`), 모든 판 `OVER_SLOW_STOP=0`. 로봇 코드는 묶음 `1f7cf743` 그대로이고, 판 전에 이 브랜치 `0407fe5e`의 `tools/real_pode`를 배포했다(바뀐 로봇 파일은 `~/nav2fleet_real/bag_record.sh`와 `README.md`). 값은 `run_table.py`가 낸 것이고 판별 원문은 `analysis/table_<판>.txt`에 있다.

### 4.1 돈 판

| 판 | 조건 | 시작 | 주문 | 비고 |
|---|---|---|---|---|
| `1204_mux1` | `SSH_MUX=1` | 14:41:22 | 끝까지(RETREAT_DONE) | PC에 RViz 1벌 |
| `1204_mux2` | `SSH_MUX=1` | 14:45:52 | **무효** | 판을 돌리는 도우미(판 밖 스크립트)가 run 로그의 "…P-1에 서면 Ctrl+C" 안내 줄을 끝 표시로 잘못 읽어, 관제 시작 18 s 뒤(주문 전)에 PAUSE와 Ctrl+C를 보냈다. `G` 호출 0, 로봇은 움직이지 않았다. 도우미를 고치고 `1204_mux2b`로 다시 돌았다 |
| `1204_mux2b` | `SSH_MUX=1` | 14:48:13 | 끝까지 | **PC에 RViz 3벌**(앞 두 판의 RViz 창을 닫지 않아 6개 프로세스가 떠 있었다). 조건이 `1204_mux1`과 다르다 |
| `1204_mux2c` | `SSH_MUX=1` | 14:54:05 | 끝까지 | RViz 1벌. 사용자 결정으로 한 판 더 돌았다. 이 판부터 판이 끝나면 그 판의 RViz를 닫았다 |
| `1204_trim1` | `SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0` | 14:58 | **무효** | 사용자가 로봇 자리를 고치려고 기다리라고 해 관제 시작 전에 내렸다. 로봇은 움직이지 않았다 |
| `1204_trim1b` | 같음 | 14:59:58 | 끝까지 | RViz 1벌 |
| `1204_trim2` | 같음 | 15:04 | **무효** | 위와 같은 까닭으로 관제 시작 전에 내렸다 |
| `1204_trim2b` | 같음 | 15:06:06 | 끝까지 | RViz 1벌 |
| `1204_trim_rpp` | 같음 + `CTL=RPP` | 15:10:03 | 끝까지 | RViz 1벌. 내릴 때 스크립트의 PAUSE 호출이 `timeout 10`을 넘겨 4분 9초 동안 끝나지 않았다(그 프로세스 하나를 손으로 끝냈다). 판 창(관제 시작 ~ Ctrl+C)은 그 전에 끝나 표의 값에는 들지 않는다 |

- 판 사이에 사용자가 로봇을 P-1에 다시 놓은 것: `1204_mux2c` 앞, `1204_trim1b` 앞, `1204_trim2b` 앞, `1204_trim_rpp` 앞.
- 분기 A(2절): `1204_mux1`의 몰림이 0묶음이라 `1204_watch7`은 돌지 않았다.

### 4.2 값

| 판 | 호출 | p50 · p95 · 최대(ms) | 50 ms 초과 | 예측 평균(ms) · 0.5 ms 초과 | 주기 놓침 (나) · (가) | 보드 CPU 평균 · p95(%) | 몰림 초 · `sshd` 초 · 새 로그인 | 온도 시작 → 끝(°C) · `throttled` | 끝 자세(P-1과 차) |
|---|---|---|---|---|---|---|---|---|---|
| `1204_mux1` | 321 | 12.170 · 22.282 · 31.338 | 0 | 0.0857 · 1/321(0.31 %) | 3 · 3 | 72.0 · 86.5 | 0 · 0 · 0 | 52.1 → 63.3 · 0x0 | 0.7 cm, 4.5° |
| `1204_mux2b` (RViz 3벌) | 317 | 11.569 · **26.406** · **56.950** | **2** | 0.0978 · 5/317(1.58 %) | 14 · 14 | 74.6 · 89.0 | 0 · 0 · 0 | 59.9 → 68.6 · 0x0 | 4.6 cm, 11.6° |
| `1204_mux2c` | 309 | 12.423 · 19.401 · 27.411 | 0 | 0.1133 · 5/309(1.62 %) | 9 · 9 | 73.7 · 89.4 | 0 · 0 · 0 | 60.8 → 70.1 · 0x0 | 4.6 cm, −2.6° |
| `1204_trim1b` | 332 | 11.454 · 20.182 · 48.481 | 0 | 0.0884 · 3/332(0.90 %) | 6 · 6 | 69.8 · 84.8 | 0 · 0 · 0 | 67.2 → 73.0 · 0x0 | 2.4 cm, 0.4° |
| `1204_trim2b` | 323 | 10.916 · 17.579 · 39.395 | 0 | 0.0982 · 7/323(2.17 %) | 1 · 1 | 69.2 · 84.8 | 0 · 0 · 0 | 67.2 → 73.0 · 0x0 | 4.1 cm, 1.5° |
| `1204_trim_rpp` (RPP) | (없음) | (없음) | (없음) | (없음) | 0 · 0 | 70.1 · 81.3 | 0 · 0 · 0 | 68.6 → 73.5 · 0x0 | 5.2 cm, −5.0° |

- "새 로그인"은 로봇 저널에서 그 판 창 안의 ssh 접속 · `systemd-logind` 새 세션 줄 수다(`robot_check/journal_1204_runs.txt`). 접속은 판 시작과 끝(수거)에만 있다.
- 도킹 오차(WORK · OUTBOUND, cm): `1204_mux1` (3.0, −3.1) · (6.4, 1.0), `1204_mux2b` (5.2, −2.0) · (4.4, 0.9), `1204_mux2c` (1.1, −4.2) · (4.9, 0.8), `1204_trim1b` (2.8, −3.7) · (4.0, 1.2), `1204_trim2b` (2.2, −3.2) · (5.0, 0.1), `1204_trim_rpp` (1.1, −1.5) · (3.7, −1.5).
- 온도는 판이 이어지며 올랐다(첫 판 시작 52.1 °C, 마지막 판 끝 73.5 °C). 뒤 판일수록 더 뜨거운 상태에서 돌았다.
- 프로세스별 CPU 평균은 `analysis/proc_mean.txt`에 있다. `BAG_LEAN=1 CPU_LOG=0`으로 줄어든 것은 top의 `python3`(주문 창 평균 18 → 6 ~ 7 %)와 `ros2`(bag, 13 ~ 15 → 11 ~ 12 %)이고, 나머지 프로세스는 판마다 같다.

### 4.3 판정 (계획 3절 그대로, 판마다)

| 판 | `compute_ms` (p95 25 ms 이하 · 50 ms 초과 0) | 예측 평균 0.05 ms 이하 | 예측 0.5 ms 초과 1 % 이하 | 주기 놓침 (나): RPP보다 3번 넘게 많지 않다 |
|---|---|---|---|---|
| `1204_mux1` | 안 | **밖** | 안 | 견줄 RPP 없음 |
| `1204_mux2b` (RViz 3벌) | **밖** | **밖** | **밖** | 견줄 RPP 없음 |
| `1204_mux2c` | 안 | **밖** | **밖** | 견줄 RPP 없음 |
| `1204_trim1b` | 안 | **밖** | 안 | **밖** (6, RPP 0) |
| `1204_trim2b` | 안 | **밖** | **밖** | 안 (1, RPP 0) |

조건별("두 판 모두 기준 안이어야 기준 안", 사용자 결정):

- `SSH_MUX=1`: 끝까지 돈 판이 셋이다. `compute_ms`만 보면 RViz 1벌 두 판(`1204_mux1` · `1204_mux2c`)은 안이고 RViz 3벌 판(`1204_mux2b`)은 밖이다. 세 판을 다 치면 `compute_ms`도 밖이다. 어느 쪽으로 읽을지는 사용자가 정한다. 예측 평균은 세 판 모두 밖이므로, 계획 3절 전체로는 어느 쪽으로 읽어도 **기준 밖**이다.
- `SSH_MUX=1 BAG_LEAN=1 CPU_LOG=0`: `compute_ms`는 두 판 모두 안이다. 예측 평균은 두 판 모두 밖이고, 주기 놓침 (나)는 `1204_trim1b`가 밖이다. 계획 3절 전체로는 **기준 밖**이다.
- 예측 평균이 0.05 ms를 넘는 것은 12-03 판들과 같다(오늘 0.086 ~ 0.113 ms). 기준은 바꾸지 않았다.

## 5. 감시 접속이 원인이었는가

- [확정] 16 ~ 17 s 간격 몰림은 판 도중에 새로 여는 ssh 접속에서 온 것이다. 접속을 하나로 유지한(`SSH_MUX=1`) 여섯 판 모두에서 판 창 안의 새 로그인이 0이었고 몰림 초(`polkitd` 5 % 이상)도 0이었다. 12-03 C1은 같은 셈으로 6묶음이었고 그 초마다 로봇 저널에 ssh 접속 · 새 세션이 찍혀 있다(3절).
- [확정] 12-03 다섯 판에서 초과가 몰려 있던 자리(가는 길 구간 시작 뒤 5.5 ~ 7.5 s, 주문 3번 판은 22.9 ~ 24.3 s에도 있었다)의 초과는 오늘 `G` 다섯 판 어디에도 없다(`analysis/leg_start.txt`: 40 ms를 넘은 호출은 구간 시작 0.06 ~ 0.34 s와 `1204_mux2b`의 3.97 s 41.1 ms뿐이다).
- [확정] 몰림이 50 ms 초과의 하나뿐인 원인은 아니다. `1204_mux2b`는 몰림이 0인데 2번 넘었다(가는 길 구간 시작 0.07 s에 53.6 ms, 돌아오는 구간 시작 0.34 s에 56.9 ms. `analysis/over_1204_mux2b.txt`). 그 초의 top에 `polkitd` · `sshd`는 없다.
- [확정] 큰 값이 구간 시작 직후에 난다. 구간 첫 1 s 안의 최대값: `1204_mux1` 31.3, `1204_mux2b` 53.6 · 56.9, `1204_mux2c` 26.5, `1204_trim1b` 48.5, `1204_trim2b` 39.4 ms(12-03 C1 bag을 같은 방법으로 보면 44.8 ms). 50 ms 문턱 근처여서 판마다 넘거나 넘지 않는다.
- [추측] 구간 시작 직후의 큰 값은 `G`가 구간을 넘겨받은 직후의 호출이 무거워서로 보인다. 무엇이 무거운지는 재지 않았다.
- [추측] `1204_mux2b`가 넘은 것이 RViz 3벌 때문인지는 알 수 없다. 프로세스별 CPU 평균은 RViz 1벌 판과 거의 같고(`analysis/proc_mean.txt`), 한 판뿐이다.
- [추측] `BAG_LEAN=1 CPU_LOG=0`은 보드 CPU 평균을 약 2 ~ 5 %p 낮췄다(72.0 ~ 74.6 → 69.2 ~ 69.8 %). `compute_ms` p95가 낮아졌는지는 두 판씩으로는 가를 수 없다(17.6 ~ 20.2 대 19.4 ~ 26.4 ms, 온도도 다르다).
- 주기 놓침은 `G` 판에서 1 ~ 14, RPP 판에서 0이다. 모두 구간 창 안이다((가) = (나)).

## 6. 로봇 쪽 후보 (제안만. 이번에 바꾼 것은 없다. 사용자가 정한다)

| 후보 | 지금 쓰는 CPU(한 코어 기준 %) | 끄면 잃는 것 | 제안 |
|---|---|---|---|
| `jupyter-notebook` 서비스 | 부팅 직후 15, 뒤에 4 ~ 5 | 로봇에서 노트북을 여는 기능(판에 쓰지 않는다) | 끈다. ROS 그래프와 무관하다 |
| 데스크톱(`graphical.target`: gdm 로그인 화면, `gnome-shell` 3 ~ 8, 멈춘 `plymouthd` 3.5) | 약 7 ~ 12 | 모니터를 꽂았을 때의 로그인 화면 | 끈다(`multi-user.target`). ROS 그래프와 무관하다 |
| `joint_state_publisher` | 16 ~ 18(모든 판에서 늘) | 바퀴 · 캐스터 링크 TF. `/joint_states`를 받는 것은 `robot_state_publisher`와 자기 자신뿐이다(3절) | 가장 크지만 제조사 launch(`upload_robot.launch.py`)를 건드려야 한다. 위 둘을 먼저 하고, 이것은 따로 한 판으로 TF가 그대로인지 확인하며 한다 |
| 블루투스 | `ble_server.py` 0.3 | `pinky-ble` 기능 | 그대로 둔다. 얻는 것이 작다 |

- 위 후보는 보드 CPU 평균(약 70 %)을 낮추는 것이다. 오늘 남은 기준 밖 항목(예측 평균, 구간 시작 직후의 큰 호출, 주기 놓침)이 이것으로 풀리는지는 재지 않았다.
- `SSH_MUX=1`은 로봇을 바꾸지 않고 몰림을 없앤다. 실물 판 스크립트의 기본값으로 삼을 만하다(이 브랜치에서는 기본값을 바꾸지 않았다).

## 7. 판 뒤 상태와 남은 것

- pode2: 스택 내려감(남은 스택 프로세스 0), `throttled=0x0`. 코드 묶음 `1f7cf743`, `~/nav2fleet_real`은 이 브랜치 `0407fe5e`의 `tools/real_pode`다. 로봇 설정은 바꾸지 않았다. 판 bag은 로봇 `~/nav2fleet_real/bags/1204_*`에 남아 있다.
- PC: 디스커버리 서버(11811)는 켜 둔 채다. RViz는 모두 닫았다.
- pode2는 FollowWall 판에 넘기지 않는다(15:16 FollowWall 세션이 전한 사용자 말: CPU 판 뒤 이어서 쓰지 않는다, 통합 테스트).
- 고치지 않은 것: `order_g.sh`의 내리는 단계 PAUSE 호출(`timeout 10 ros2 service call`)이 TERM에 끝나지 않으면 스크립트가 거기서 멈춘다(`1204_trim_rpp`에서 4분 9초). `timeout -k`가 없다.

기록 파일:

| 파일 | 내용 |
|---|---|
| `runs/run_<판>.log`, `runs/fleet_<판>.{out,jsonl}`, `runs/gwatch_<판>.txt` | 판 스크립트 로그, 관제 출력, 감시 기록 |
| `runs/pcbag_<판>/` | PC에서 받은 bag(`.mcap.zst`, `zstd -d`로 푼다) |
| `robot/<판>/`, `robot/launch_HHMMSS.log`, `robot/top_<판>.txt`, `robot/cpu_<판>.csv` | 로봇 bag(`.mcap.zst`), launch 로그, top 1초 기록, `cpu_log.py` 기록(`CPU_LOG=1` 판만) |
| `analysis/table_<판>.txt` | `run_table.py` 출력과 끝 AMCL 자세 |
| `analysis/leg_start.txt`, `analysis/over_1204_mux2b.txt`, `analysis/proc_mean.txt` | 구간 시작 직후의 호출, 초과 호출의 앞뒤 초 top, 프로세스별 CPU 평균(만든 스크립트 `analysis/*.py`) |
| `robot_check/journal_1204_runs.txt` | 판 창마다의 새 로그인 수와 14:40 ~ 15:18 로봇 저널의 ssh 줄 |

무효 판(`1204_mux2`, `1204_trim1`, `1204_trim2`)의 기록도 그대로 두었다.
