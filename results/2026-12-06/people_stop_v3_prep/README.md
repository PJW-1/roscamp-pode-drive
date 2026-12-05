# TT-73 12-06 준비: 새 G3 지표를 12-05 오후 판 기록에 다시 돌린 결과

- 새 판을 돌리지 않았다. 12-05 오후 판 기록(WSL `~/gz_runs/people_hold_on/legs` 70판, `~/gz_runs/people_hold_off/legs` 40판)을 읽기만 했다. 판 조건은 `results/2026-12-05/people_stop_hold_gz/README.md`와 같다.
- 지표 코드: `tools/nav_bench/people_report.py`의 `resume_last()`(이 브랜치). 옛 칸 `resume_s` · `resume_fixed_s`는 그대로 두고 새 칸을 더했다. 판정 기준 문서는 바꾸지 않았다. 이 표는 판정이 아니다.
- 명령: `bash results/2026-12-06/people_stop_v3_prep/run_report.sh`(WSL). 출력 `people_hold_on_people.csv` · `people_hold_off_people.csv` · `*_people_report.txt`.

## 1. 새 정의(`resume_last()` 설명과 같다)

- 고정 띠: 로봇이 선 순간(`stop`)의 자세로 고정한 곧은 띠(`in_zone`, 옛 `resume_fixed_s`와 같다).
- 움직임: 0.2 s 창의 속도가 0.02 m/s를 넘거나, 같은 창의 yaw 속도가 0.1 rad/s를 넘음. 제자리 회전도 움직임이다. 0.1 rad/s는 `pode_fsm`이 "섰다"를 가르는 회전 문턱(`stopped_turn_rps`, `pode/pode_fsm/pode_fsm/params.py:19`)과 같다.
- 떠남 D: 선 뒤 처음으로 "움직이면서 사람이 고정 띠 밖"인 표본.
- 마지막 나감 E: D가 든 "사람이 고정 띠 밖" 구간의 첫 표본. 사람이 선 뒤 D까지 한 번도 띠에 없었으면 선 순간.
- `resume_last_s` = t(D) − t(E). 음수가 없다. 사람이 나간 때 이미 움직이고 있으면 0. D가 없으면 빈 값(`resume_last_missing`).
- `resume_last_early_go`: 선 뒤 D 전(D가 없으면 끝까지)에 사람이 고정 띠 안에 있는 동안 움직였는가(회전 포함). 적기만 한다.
- `turn_s`: D부터 처음으로 속도가 0.02 m/s를 넘은 때까지. D가 제자리 회전이면 회전 시간, 바로 앞으로 가면 0.
- 요약: `resume_last_missing`, `resume_last_s_max`, `resume_last_early`, `turn_s_max`.

## 2. 옛 G3(`resume_fixed_s`)와 새 G3(`resume_last_s`), 켬 판(`people_hold_on`)

| 장면 | 반복 | 옛 `resume_fixed_s` | 새 `resume_last_s` | 새 `early` | `turn_s` |
|---|---|---|---|---|---|
| p_pass | 0 | 2.05 | 2.05 | 아님 | 0 |
| p_pass | 1 | 3.31 | 1.73 | 아님 | 0 |
| p_pass | 2 | 3.71 | 1.98 | 아님 | 0 |
| p_pass | 3 | 3.13 | 2.09 | **참** | 1.04 |
| p_pass | 4 | 2.20 | 2.20 | 아님 | 0 |
| p_pass | 5 | 없음(TIMEOUT) | 없음 | 참 | 없음 |
| p_pass | 6 | 3.46 | 1.84 | 아님 | 0 |
| p_pass | 7 | 2.27 | 2.27 | 아님 | 0 |
| p_pass | 8 | 2.09 | 2.09 | 아님 | 0 |
| p_pass | 9 | 3.42 | 1.73 | 아님 | 0 |
| p_stand | 0~9 | 2.05 ~ 2.27 | 옛 값과 같음(2.05 ~ 2.27) | 모두 아님 | 모두 0 |

- p_pass 요약: 옛 최대 3.71 s(3.0 s 넘은 판 5개, 없음 1), 새 최대 2.27 s(3.0 s 넘은 판 0개, 없음 1 = 반복 5 TIMEOUT), 일찍 감 옛 1 → 새 2 [확정](`people_hold_on_people_report.txt`).
- p_stand 요약: 옛 · 새 모두 최대 2.27 s, 없음 0, 일찍 감 0 [확정].
- 반복 1 · 2 · 6 · 9의 새 값(1.73 ~ 1.98 s)은 12-05 README 2.3절의 "마지막 나감 → 움직임"(같은 값)과 맞는다 [확정].
- 반복 3 [확정]: 로봇이 선 139.68 s부터 141.12 s까지 yaw 0.08 → 1.09 rad로 제자리에서 돌았고, 그동안 사람은 고정 띠 안에 있었다(문턱 0.1 rad/s를 넘음, 139.68 s에 0.18 rad/s). 그래서 새 정의는 "일찍 감"을 참으로 적는다. 12-05 README 2.3절이 "로봇이 왜 북쪽을 보고 서 있었는지는 보지 않았다"고 적은 것이 이 회전이다. 떠남은 143.42 s의 회전 시작이고(사람은 141.34 s에 나감), 앞으로 간 것은 144.47 s다. 그래서 새 값 2.09 s · `turn_s` 1.04 s다. 감속 구간에서 제자리 회전 명령이 그대로 지나간 것으로 보인다(`applyCap`은 |v|가 상한 밑이면 명령을 그대로 둔다) [추측].
- 끔 판(`people_hold_off`)은 사람 앞에서 PeopleStop이 없으므로 값이 0 근처이고 `early`가 대부분 참이다(csv 참고). 판정 장면이 아니다.

## 3. p_loop 접촉 풀어 보기(`people_contacts.py`, 켬 판)

- 명령: `bash results/2026-12-06/people_stop_v3_prep/run_contacts.sh`(WSL). 출력 `people_hold_on_p_loop_contacts.tsv`.
- 접촉 38번(12-05 README와 같은 수) [확정]:
  - 34번: 로봇 속도 0.007 m/s 밑, yaw 속도 0.01 rad/s 밑, 기다림 중(`people_diag` state `wait`). 서서 기다리는 로봇에 사람 대역(0.01 ~ 0.10 m/s)이 와서 닿았다. 12-05 README 2.2절의 [추측]이 기록으로 맞다.
  - 1번(반복 5, 9.36 s): 로봇 0.007 m/s, yaw 속도 0.25 rad/s, state `wait`.
  - 3번(반복 0 9.49 s, 반복 2 9.39 s, 반복 6 9.38 s): 로봇이 0.11 ~ 0.12 m/s로 가는 중, state `go`, `people_wait` 거짓. 사람 0.10 m/s. 이 셋은 로봇이 움직이는 동안의 접촉이다. 사람이 띠 밖(옆)에서 들어왔는지는 보지 않았다.
  - 반복 5의 두 줄(58.14 s, 66.27 s)은 `people_wait` 거짓 · state `wait`이다. 5 Hz 신호와 진단 줄의 시각 차이로 보인다 [추측].

## 4. 정할 것(사용자)

1. 상한을 넘긴 뒤 관제가 다른 길을 주면 고정 띠를 놓을지. 지금은 로봇이 5 cm 넘게 움직이지 않으면 옛 고정 띠와 둘레 검사를 그대로 두므로, 다른 길도 옛 띠 때문에 막힐 수 있다. 바꾸지 않았다.
2. 감속 구간에서 제자리 회전 명령이 그대로 지나가는 것(2절 반복 3, `applyCap`은 |v|가 상한 밑이면 명령을 그대로 둔다)을 막을지. 바꾸지 않았다.

## 5. 못 한 것

- 새 플러그인 값(`people_stop_ahead`, `people_stop_wait_cap_s`)으로 판을 돌리지 않았다(Gazebo는 주 세션 몫).
- p_loop 움직이는 중 접촉 셋의 기하(사람이 어느 쪽에서 들어왔는지)를 보지 않았다.
