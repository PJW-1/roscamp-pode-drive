# MPPI(A3g) ETA 프로필 값 재기 결과 (2026-12-14, 실물 기록 재생)

기준: 같은 폴더 `criteria.md`(29ffca612, 분석 전에 커밋). 분석: `eta_mppi.py`(97eb9cc17, 분석 전에 커밋), 결과 표 `analysis/table.md`, 숫자 `analysis/result.json`.
분석 뒤 Codex 지적으로 판정 줄 두 곳을 고쳤다(회전 조각 부족 표시를 모든 판정에 붙임, 쓸 판이 0개일 때도 판정 줄을 냄). 고친 코드로 다시 돌려 표와 숫자가 똑같음을 확인했다.

**판정: 재지 못함 (UNMEASURED: clean nav_goal legs 19 < 30).** `eta_profiles.mppi`는 빈 값(null) 그대로 두고, 기본 `eta_profile: rpp`도 그대로다.

## 1. 판과 재생

| 판 | 기록 | 재생한 관제 코드 | 재생 | nav_goal 조각(운반 pode1 · pode3) | 깨끗한 조각 | 끝 회전 재기 조각 |
|---|---|---|---|---|---|---|
| s3 | `fleet_1214_s3.jsonl` | `39ef22a21` | 기록과 같음 | 6 | 6 | 1 |
| s5_a3g | `fleet_1214_s5_a3g.jsonl` | `470f1d030` | 기록과 같음 | 6 | 6 | 2 |
| s7_a3g | `fleet_1214_s7_a3g.jsonl` | `d2c7a43f3` | 기록과 같음 | 7 | 7 | 2 |
| (참고) s5_rpp2 | `fleet_1214_s5_rpp2.jsonl` | `470f1d030` | 기록과 같음 | 6 | 6 | - |

- 뺀 판: 없음. 세 판 모두 그 판을 돌린 관제 코드로 재생해 "same as recorded"였다.
- 청소 로봇(pode2, RPP) 조각은 분석 코드가 처음부터 뺀다. 19조각 모두 pode1 · pode3 것이다.
- 서 있던 시간이 2 s 넘는 조각은 0개라 19조각 모두 깨끗했다. 판마다 조각이 6 ~ 7개뿐이다. [추측] 주문 4건 판에서 운반 로봇 다리 대부분이 고정 경로(FollowPath)라 Nav2 goal 조각이 적다. 경로 종류별로 세어 보지는 않았다.
- 재생 중 표준 오류는 지도 경고 두 줄(`express` · `out_front`가 몸 반지름 안을 지남)이 판마다 되풀이된 것뿐이다(`analysis/stderr_counts.txt`).

## 2. 세 값 (참고, 판정에는 "재지 못함")

| 값 | rpp 값 | 잰 값 | 95 % 구간(조각 bootstrap) | 판마다 | 조각 수 |
|---|---|---|---|---|---|
| `nav_eta_speed_ratio` (ETA 거리 / 움직인 시간 / 0.12) | 1.0 | 0.600 | 0.525 ~ 0.675 | s3 0.618, s5 0.623, s7 0.564 | 19 |
| `nav_turn_rps` (끝 회전 각 / 시간) | 1.0 | 0.771 rad/s | 0.668 ~ 0.871 | s3 0.907, s5 0.681, s7 0.822 | 5 |
| `nav_goal_tolerance_m` | 0.05 | 0.05 (로봇 코드 C `general_goal_checker`) | - | - | - |

- 참고(판정에 안 씀): 받은 자세로 달린 거리 / 움직인 시간 / 0.12 = 0.703.
- 끝 회전 재기 조각은 5개로, 회전 값을 내는 하한(5개)에 꼭 걸렸다.

## 3. 판단 ETA 오차 (깨끗한 조각, 0.5 s마다 표본, 예측 − 실제)

| 프로필 | 값 | 묶음 | 표본 | 평균 오차 | MAE | 90 % 절대 |
|---|---|---|---|---|---|---|
| rpp 값 | 1.0 / 1.0 / 0.05 | 세 판 | 498 | -2.091 s | 2.132 s | 5.240 s |
| rpp 값 | | s3 / s5_a3g / s7_a3g | 150 / 165 / 183 | -1.860 / -2.483 / -1.928 | 1.905 / 2.509 / 1.979 | |
| 잰 값으로 낸 제안 | 0.6 / 0.75 / 0.05 | 세 판 | 498 | +1.794 s | 2.417 s | 5.440 s |
| 잰 값으로 낸 제안 | | s3 / s5_a3g / s7_a3g | | +2.335 / +1.349 / +1.751 | 2.613 / 1.911 / 2.714 | |

- 판 하나 빼고 맞추기: 나머지 판으로 낸 값(0.59 · 0.59 · 0.62 / 1.0 / 0.05)이 뺀 판에서 나아진 것은 1/3(s5_a3g만)이다.
- 30조각 조건을 빼고 12-11 규칙만 대도 판정은 "유지"다. 제안 값이 MAE를 2.132 → 2.417 s로 오히려 늘리고, 판 하나 빼고 맞추기도 1/3이기 때문이다.
- rpp 값은 A3g 판에서 ETA가 실제보다 평균 2.1 s 짧다(오차 거의 전부가 짧은 쪽).
- 참고 판 s5_rpp2(RPP 주행)에 rpp 값을 대면 깨끗한 조각 MAE 1.559 s, 평균 오차 -1.534 s(표본 153)다. A3g 판의 ETA가 RPP 판보다 조금 더 짧게 나온다.
- `--scan` 참고(판정에 안 씀): 비율만 바꾸면 MAE가 1.0에서 2.132 s, 0.8에서 1.413 s로 줄어든다. 0.8이 훑은 범위의 끝이라 가장 작은 곳은 범위 밖(0.8 아래)일 수 있다. 회전만 바꾸면 0.7에서 2.049 s로 차이가 작다.
- 시간으로 잰 비율(0.60)과 MAE가 줄어드는 쪽(0.8 이하)이 크게 다르다. [추측] 움직인 시간에 출발 회전(RotationShim, 방향 차이 0.5 rad 넘으면 제자리 회전)과 가속이 들어가 비율이 낮게 잡히고, 조각 중간 표본은 순항 속도에 가까워 예측이 길어진다. 확인하지 않았다.

## 4. 시연 프로필 스위치

- 키트(`tools/real_pode/transport_cleaner/`)에는 `eta_profile`을 바꾸는 스위치가 없다. 바꾸려면 `fleet_params.sh`에 `CLEAN_AVOID`와 같은 꼴의 스위치(예: `ETA_PROFILE`, 비면 그대로, `rpp` · `mppi`면 `eta_profile` 키에 씀, 키가 없으면 거절)와 `conf.sh` 유지 목록, `test_fleet.sh` 검사가 필요하다.
- 지금 `mppi` 값이 빈 값이라 `ETA_PROFILE=mppi`로 띄우면 관제가 시작하지 않는다. 스위치는 mppi 값을 채운 뒤에야 쓸모가 있다. 만들지 않았다.

## 5. 쓴 자료 (`inputs/`)

판마다 폴더 하나에 분석에 쓴 기록과 그 판의 설정 · 시작 로그를 모았다. 원본은 이 PC `/home/ane/iponic_runs/transport_cleaner/`와 `~/real_1214/step*/`에 있고, 풀어서 원본과 md5가 같음을 확인했다.

| 폴더 | `fleet_record.jsonl.gz` 원본 | 함께 둔 것 | 재생 코드 |
|---|---|---|---|
| `inputs/s3` | `fleet_1214_s3.jsonl` | `fleet_params.yaml`, `start.log`(NAV_CTL=a3g), `run.log`(commit 39ef22a21), `env.sh` | `39ef22a21` |
| `inputs/s5_a3g` | `fleet_1214_s5_a3g.jsonl` | `fleet_params.yaml`, `start.log`(NAV_CTL a3g), `fleet5.sh`(470f1d03 확인) | `470f1d030` |
| `inputs/s7_a3g` | `fleet_1214_s7_a3g.jsonl` | `fleet_params.yaml`, `start.log`(NAV_CTL a3g), `fleet7.sh`(d2c7a43f 확인) | `d2c7a43f3` |
| `inputs/s5_rpp2`(참고) | `fleet_1214_s5_rpp2.jsonl` | `fleet_params.yaml`, `start.log`(NAV_CTL=rpp), `fleet5.sh` | `470f1d030` |

- 로봇 코드(tolerance · RotationShim 값을 읽은 곳)는 세 판 모두 C `8e95427ae`다.
- 로봇 bag은 쓰지 않았다(분석은 관제 기록만 읽는다). 그래서 넣지 않았다.

## 6. 다시 돌리기

```bash
# 저장소 뿌리에서. 재생 코드 작업 폴더(분리)와 로봇 코드 작업 폴더를 먼저 만든다
for c in 39ef22a21 470f1d030 d2c7a43f3; do git worktree add --detach ~/ros2camp/wt/eta-src-${c:0:4} $c; done
git worktree add --detach ~/ros2camp/wt/c-1214 8e95427ae   # 이미 있으면 건너뜀
E=results/2026-12-14/eta_mppi W=~/ros2camp/wt
python3 $E/eta_mppi.py \
  --run s3=$E/inputs/s3/fleet_record.jsonl.gz@$W/eta-src-39ef \
  --run s5_a3g=$E/inputs/s5_a3g/fleet_record.jsonl.gz@$W/eta-src-470f \
  --run s7_a3g=$E/inputs/s7_a3g/fleet_record.jsonl.gz@$W/eta-src-d2c7 \
  --ref s5_rpp2=$E/inputs/s5_rpp2/fleet_record.jsonl.gz@$W/eta-src-470f \
  --robot-code $W/c-1214 --scan --json result.json --label "12-14 실물 A3g 3판 재생" > table.md
```

- ROS를 source하지 않고 돌린다. `.gz` 기록은 분석이 임시 폴더에 풀어 쓴다.
- 이 명령(저장소 안 gz 기록)으로 다시 돌린 표 · json이 `analysis/`와 똑같음을 확인했다.

## 7. 기록이 더 들어오면 이어 하기

1. 새 A3g 판(운반 로봇 `NAV_CTL=a3g`)의 관제 기록을 `inputs/<판 이름>/fleet_record.jsonl.gz`로 넣고, 그 판의 `fleet_params.yaml` · 시작 로그와 **그 판을 돌린 관제 코드 커밋**을 함께 적는다(재생은 그 커밋으로 해야 기록과 같다).
   - 로봇 bag의 costmap(`BAG_COSTMAP`)은 이 분석에 필요 없다.
   - 기록 params의 rpp 세 값 · `nav_speed_mps` · `nav_pass_m`이 위 세 판과 다르면 분석이 그 판을 뺀다.
2. 돌리기 전에 판 목록을 이 폴더에 새 기준 문서로 커밋한다. 판정 규칙은 `criteria.md` 3절 그대로다(깨끗한 조각 30개를 넘으면 그 규칙으로 판정이 난다).
   - 시간으로 잰 비율과 MAE가 가장 작은 비율이 다른 문제(3절 마지막 줄, 12-11 RPP 판에서도 잰 값 0.86 · MAE가 가장 작은 값 0.96)를 방법에 반영하려면, `criteria.md` 4행대로 바꾼 까닭을 `criteria.md` 끝에 따로 적고, 결과 보고에 **원래 기준(3절)의 판정도 함께** 낸다. 이미 본 결과에 맞춰 새 규칙만으로 판정하지 않는다.
3. 위 6절 명령에 `--run <판 이름>=<gz>@<코드 작업 폴더>`를 더해 모든 판을 한 번에 다시 돌린다. 판 하나 빼고 맞추기는 판 수에 맞춰 절반 넘게 나아져야 한다.
4. 판정이 "바꿈"이면 두 yaml(`fleet_params.yaml`, `fleet_params_real.yaml`)의 `eta_profiles.mppi`를 채운다. 시연에서 mppi 프로필을 쓰려면 4절의 키트 스위치가 따로 필요하다(사용자 결정).

- 깨끗한 조각 30개를 채우려면 지금 꼴의 판(판마다 6 ~ 7조각)이 2판쯤 더 필요하다. Nav2 goal 조각이 많은 장면이면 더 적게 든다.
