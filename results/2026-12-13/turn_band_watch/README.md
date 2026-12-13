# 감속 회전 구간(TurnBandShim) 보기 판 — 2026-12-13

사용자 12-13 14:00 지시 2 · 3에 따라 만들었습니다. **판정하는 판이 아니고 Gazebo 화면으로 보기만 하는 판입니다.**
보기 판 결과로 합격 · 불합격을 정하지 않습니다. 좋은 숫자가 나오면 판 전 기준을 새로 적고 정식 판을 따로 돕니다.
제품 기본값(TB 기본 꺼짐, 실물 · 시뮬 기본 설정)은 바꾸지 않았습니다. main 병합 · 팀 push · 배포는 하지 않습니다.

## 부르는 법 (WSL)

```bash
W=/mnt/c/Users/pjw/ros2camp/wt/tbwatch-1213/results/2026-12-13/turn_band_watch
bash $W/watch_tb.sh hold        # 칸 1(~/ros2camp/.heavy_run.lock)을 잡아 쥔다. 남이 쥐고 있으면 기다린다(뒤에서 부름)
bash $W/watch_tb.sh tb          # Gazebo 화면 + rviz로 구간을 REPEATS(기본 2)번 돈다
TB_V_MIN=0.05 TB_MAX_DEG=60 bash $W/watch_tb.sh tb   # 숫자를 바꿔 다시
bash $W/watch_tb.sh a3g         # 같은 장면을 A3g로(비교용)
bash $W/watch_tb.sh release     # 사용자가 "끝"이라고 하면 칸 1을 놓는다(도는 판이 있으면 거절)
```

숫자(괄호는 어제 판 값): `TB_MIN_DEG`(29), `TB_MAX_DEG`(75, 바깥 RotationShim 문턱도 같이 바뀜), `TB_V_MAX`(0.12),
`TB_V_MIN`(0.03), `TB_W`(1.0), `TB_CHECK_S`(1.0). 모르는 `TB_` 이름이나 플러그인 범위 밖의 값이면 띄우지 않습니다.

## 조건

어제 판(`results/2026-12-12/turn_band`, `run_tb.sh` → `v2_chain.sh` → `tune_cell.sh` → `run_bench.sh`)과 같습니다.

- 장면 `results/2026-12-12/turn_band/scenes/tb_drop.yaml`: 로봇이 x 0.62를 넘으면 카트가 (0.90, 1.40)에서 (0.90, 0.645)로 미끄러져 통로에 들어옵니다.
- 출발 O_IN → goal M_E, `nav_map_variant:=a1`, 명령 응답 모형(`v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`), 각가속도 20, odom 30 Hz, lidar 잡음 0.003.
- 설치본 `~/gg_build/turnband/install`(어제 판 설치본), 도메인 92.
- 띄우기 전에 어제와 같은 확인을 합니다: A3h `check_setup.py`(설치본 costmap · 지도 · 덮어쓰기 합성), `tb_check.py`(설치본 · 별칭), 도메인 빈칸 확인(`precheck_home.sh`).

어제와 다른 점은 아래와 같습니다.

| 다른 점 | 까닭 |
|---|---|
| `gui:=true rviz:=true` | 보기 판의 목적입니다. run_bench.sh의 `gui:=false rviz:=false` 뒤에 붙여 뒤의 값이 이깁니다(14:08 판에서 `gz sim -g`와 rviz2가 뜬 것을 확인함). |
| bag을 남기지 않음 | 보기 판이라 필요 없습니다. |
| 한 번 띄울 때 controller 하나를 REPEATS(기본 2)번 | 사용자 지시("`watch_tb.sh tb` 또는 `a3g`")와 사용자 말 "두 판 정도만 보여주면 돼"를 따랐습니다. 어제 판은 A3g · TB를 ABBA로 다섯 번씩 돌았습니다. |
| 구간 사이 Enter를 기다리지 않음 | 지시에는 "출발점에 돌아가 Enter를 기다린다"가 있었지만, 사용자 말 "두 판 정도만"에 따라 두 판을 이어서 돌고 끝나게 했습니다. Enter 대기는 bench_node 수정과 입력용 창이 필요합니다. 같은 숫자로 더 보려면 `watch_tb.sh tb`를 다시 부릅니다. |

구간 사이에는 bench_node가 RPP(`FollowPathGoal`)로 출발점에 돌아갑니다. 이 귀환은 재지 않습니다.

## 판마다 한 줄

`watch_line.py`가 구간 기록(`<칸>/legs/*.json`)이 생길 때마다 한 줄을 찍고 `<칸>/lines.txt`에 남깁니다.
계산은 어제 판정 도구를 그대로 씁니다.

- 가던 중 제자리 회전: `tb_judge.in_drive_turns`
- 0.5 s 넘는 멈춤 수와 시각: `tb_judge.long_stops`와 같은 규칙. 시각을 얻으려고 같은 고리를 한 번 더 돌고, 수가 `long_stops`와 다르면 오류를 냅니다. 시각은 구간 시작부터 잰 초이고, 괄호 둘째 값은 멈춘 길이입니다.
- 몸 최소 거리 · 닿음 · 구간 시간 · 성공: `metrics.leg_metrics`
- 실시간 비: `a4_analyze.rtf`
- 제어 주기: 그 controller 계산 시각 간격의 중앙값(MPPI는 20 Hz 설정)

어제 판 기록(`~/gz_runs/turn_band_2026-12-12/sim/TB_drop/legs`)에 돌려 `judge/summary.md`의 열 판과 숫자가 모두 같음을 확인했습니다.

## 보기 판 기록

결과는 `~/gz_runs/turn_band_watch_2026-12-13/<칸>/`(WSL)에 남습니다. 칸마다 `lines.txt`, `watch_override.yaml`, `override.txt`, `check_setup.txt`, `tb_check.txt`, `cell.out`, `legs/`가 있습니다.
WSL git이 Windows worktree를 읽지 못해 `cell.txt`의 git 줄은 비어 있습니다. 코드는 이 브랜치 커밋입니다.

| 시각 | 칸 | 숫자 | 판 | 줄 |
|---|---|---|---|---|
| 14:08 ~ 14:10 | watch_tb_1213_140817 | 기본(29 · 75 · 0.12 · 0.03 · 1.0 · 1.0) | TB 0 | 제자리 회전 1 · 0.5 s 멈춤 0 · 몸 최소 0.023 m · 닿음 0 · 구간 18.4 s · 실시간 비 1.00 · 제어 20.8 Hz · 성공 |
| | | | TB 1 | 제자리 회전 2 · 0.5 s 멈춤 0 · 몸 최소 0.013 m · 닿음 0 · 구간 17.6 s · 실시간 비 1.00 · 제어 20.8 Hz · 성공 |

14:08 판은 Codex 지적을 고치기 전 코드(070043e91)로 돌았습니다. 그때 덮어쓰기의 문턱은 1.308997 rad로, 원본 1.309와 0.000003 rad 다릅니다(플러그인 허용 1e-3 안). 지금 코드는 기본 숫자이면 원본 값을 그대로 둡니다.

## 검토

Codex 한 번(`~/codex-review.md` "turn band watch runner"). 지적 7건을 직접 확인한 결과는 아래와 같습니다.

| 지적 | 판단 | 처리 |
|---|---|---|
| 1 `WATCH_NO_LOCK=1`로 잠금 없이 돌 수 있고, 도는 중 release가 잠금을 풀 수 있음 | 맞음 | 우회 변수를 없앴고, 도는 판이 있으면 release를 거절합니다 |
| 2 같은 holder로 두 판이 겹칠 수 있음 | 맞음 | `run.lock`으로 한 번에 한 판만 돕니다 |
| 3 pid 재사용 시 남의 프로세스에 신호 | 가능성 있음 | 명령행이 정확히 `watch_tb_hold infinity`이고 칸 1 잠금 파일을 열고 있는 프로세스만 holder로 봅니다 |
| 4 어제의 check_setup.py가 빠짐 | 맞음 | 띄우기 전에 돌립니다. 메모리 확인은 run_bench.sh의 3072 MB 확인이 그대로 있습니다 |
| 5 반복 수 · controller 순서가 어제와 다름 | 맞지만 지시대로 | 위 "다른 점" 표에 적었습니다 |
| 6 마지막 구간 줄이 빠질 수 있음, 읽기 실패를 다시 보지 않음 | 맞음 | 막 쓰인 기록이 있으면 끝내지 않고, JSON 읽기 실패는 다섯 번까지 다시 봅니다 |
| 7 기본 문턱이 1.308997로 원본 1.309와 다름 | 맞음 | 기본 숫자이면 원본 값을 둡니다 |

재검토(고친 코드 070043e91..63a6f4a27)에서 나온 6건도 직접 확인하고 고쳤습니다.

| 지적 | 판단 | 처리 |
|---|---|---|
| 판 시작과 release가 엇갈리면 잠금 없이 판이 돎 | 맞음 | 판과 release가 모두 `run.lock`을 먼저 잡습니다. 판은 그 잠금을 쥔 채로 칸 1을 확인하고 끝까지 돕니다 |
| 부모만 죽으면 자식 판이 도는데 release가 됨 | 맞음 | pid 파일 대신 `run.lock` flock을 봅니다. Gazebo · Nav2 자식이 fd를 물려받으므로 자식이 사는 동안 release는 거절됩니다. 줄 찍는 도구는 그 fd를 닫고 부모가 없어지면 끝납니다 |
| 칸 1 파일을 열기만 한 프로세스도 holder로 봄 | 맞음 | fdinfo의 `lock:` 줄로 그 fd가 잠금의 주인인지 봅니다(열기만 한 fd에는 그 줄이 없음을 WSL에서 확인) |
| 빈 기록 파일 하나가 끝을 영원히 막음 | 맞음 | 빈 파일도 읽기 실패로 세어 다섯 번 뒤 "읽기 실패" 줄을 찍고 넘어갑니다 |
| 조기 실패 때 run.pid가 남음 | 맞음 | run.pid를 없앴습니다 |
| `TB_MAX_DEG=75.01`이면 문턱이 안 바뀜 | 맞음 | 정확히 75일 때만 원본 값을 둡니다 |

시험: `python3 -m pytest results/2026-12-13/turn_band_watch` 32개 통과(WSL).
