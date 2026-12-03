# Gazebo "운반 2 + 청소 1" main 기준 판: 기준 (돌리기 전에 정함, 2026-12-03)

- 브랜치 `exp/gz-cleaner-baseline-2026-12-03`(바탕 main `a52dae05`). 코드는 바꾸지 않는다. main에 병합하지 않는다.
- 이 문서는 판을 돌리기 전에 push한다. 결과를 본 뒤 기준을 바꾸지 않는다.
- `c344abc5`에서 처음 push한 뒤, 판을 하나도 돌리기 전에 Codex 검토로 재는 법을 고쳤다(끝 조건 시각, 접촉 표본, 참 자세 덮음, 멈춘 판, 띠 재생 비교). 기준 수치는 그대로다. 결과는 `docs/report_2026-12-03_gz_cleaner_baseline.md`에 적는다.

## 1. 조건

| 항목 | 값 |
|---|---|
| 코드 | main `a52dae05` 빌드 `~/gg_build/gz-base-1203`(interfaces, pc, bringup, sim, pode, arm. `pode_compute_bench` 뺌) |
| 지도 · 시나리오 | `layout:=v7 scenario:=gz_v7`(주문 8건), `sim_dock_stub:=true`, headless(`gui:=false rviz:=none`) |
| 로봇 | 운반 pode1 · pode2 + 청소 pode3(`cleaners:=pode3`), FollowWall 끔(`cleaner_follow_wall:=false`) |
| 관제 파라미터 | 기본 파일 그대로(파라미터 파일을 넘기지 않음). H4 `clean_band_from_plan` 켬(기본), keeper 켬(기본) |
| 로봇 경로 보고 | 기본(`move_plan_report` 켬, `plan_kept`) |
| odom | 기본 50 Hz. 시뮬 모델 태그 버그로 지금까지의 Gazebo가 모두 50 Hz였고, 바로잡기는 다른 브랜치에서 병합을 기다린다. 이 판도 50 Hz다 |
| 판 끝 | 출고 8건과 첫 `CLEAN_LAP_DONE`을 본 뒤 20 s, 벽시계 한도 25분(12-02 H4 판의 `full`과 같음) |
| 격리 | `ROS_DOMAIN_ID=62`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GZ_PARTITION=gz_base_1203` |
| 차례 | `~/ros2camp/.heavy_run.lock`을 잡고 한 판씩. 남의 잠금이나 다른 `gz sim`이 있으면 기다린다 |

## 2. 판 수와 버리는 판

- 쓸 판 6개. 판마다 `fleet_check.json`의 `real_time_factor`가 0.9 밑이면 그 판을 버리고(폴더를 `discard_`로 옮김) 다시 돈다.
- 시도는 많아야 10번이다. 10번 안에 쓸 판이 6개가 안 되면 있는 판으로 판정하고 그 수를 적는다.
- 실시간 비를 못 잰 판(`fleet_check.json` 없음)은 `nocheck_`로 따로 두고 시도 수에 넣는다. 버리지 않고 까닭과 함께 보고서에 적는다.
- 실행을 멈춰 끝나지 않은 판(`try_`)은 다음 실행 때 `aborted_`로 옮겨 시도 수에 넣고 보고서에 적는다. 판 폴더는 다시 쓰지 않는다.
- 버린 판의 수와 실시간 비는 보고서에 적고, 버린 판도 출고 수 · 판 끝 도달 여부를 함께 적는다(숨기지 않는다).

## 3. 합격 기준 (쓸 판 전부에 적용)

| 항목 | 재는 법 | 기준 |
|---|---|---|
| 교착 | 판 끝 조건(출고 8건 + 첫 `CLEAN_LAP_DONE`)에 25분 한도 안에 닿았는가(닿은 순간 `run_meta.txt`에 적는 `reached:` 줄) | 닿지 못한 판 0 |
| 접촉 | 시뮬 참 자세(`/<ns>/sim/truth`)에 놓은 Nav2 발자국 사이 · 벽 · 진열대와의 최소 틈. 로봇마다 모든 표본으로 잰다(`analyze_base.py` `full_gaps`, 발자국 · 지도는 `analyze_gz.py`). 엇갈린 표본은 `analyze_gz.py` `meetings` | 로봇끼리 · 벽 · 진열대 최소 틈 모두 0 초과, 엇갈린 표본 0, 그리고 세 로봇의 참 자세가 판 전체를 덮음(기록 시작 · 끝에서 5 s 안, 표본 사이 1 s 이하). 덮지 못하면 접촉 불합격으로 친다 |
| 주문 완료 | 관제 기록의 `SHIPPED` 수 | 판마다 8/8 |
| 청소 덮은 비율 | 첫 `CLEAN_LAP_DONE` 내용의 `covered … of the clean grid` | 판마다 ≥ 0.90, 평균 ≥ 0.917 |
| 한 바퀴 시간 | 첫 `CLEAN_LAP_DONE` 내용의 `lap 1 in … s` | 판마다 ≤ 335 s, 평균 ≤ 311 s |

- 덮은 비율 · 한 바퀴 시간 기준의 근거: 12-02 H4 다시 잰 판(`cleaner_h4r_2026-12-02`, 코드 `e58884d2`)의 켬 3판은 한 바퀴 290.9 · 295.8 · 301.3 s(평균 296.0), 덮은 비율 0.925 · 0.930 · 0.926(평균 0.927)이었다. 끔 3판까지 넣으면 한 바퀴 최대 317.5 s, 덮은 비율 최소 0.916(앞 판 `cleaner_h4_2026-12-02`까지 넣으면 0.901)이다.
  - 평균은 켬 평균에서 한 바퀴 +5 %(311 s), 덮은 비율 −0.01(0.917)을 여유로 둔다.
  - 판마다는 6판 최대 317.5 s의 +5 %(335 s)와, 지금까지 본 가장 낮은 값 0.901 바로 밑인 0.90으로 둔다.
- 기준을 하나라도 넘으면 불합격이고, 어느 판의 어느 항목인지 적는다. 값이 없거나 검사를 못 한 항목도 불합격으로 친다. 평균은 반올림하기 전 값으로 비교한다.

## 4. 기록만 하는 것 (판정하지 않음)

- 청소 로봇 `CLEAN_HOME` · `CLEAN_STUCK` 수(까닭 문자열 포함).
- 그 순간 운반 로봇 띠 길이: `results/2026-12-03/gz_cleaner_baseline/band_lengths.py`가 관제 기록(`fleet_record.jsonl`)을 같은 코드로 재생해, 사건 순간마다 운반 로봇 둘의 띠를 실제 경로(`clean_band_from_plan` 켬) · 곧은 선(끔)으로 그려 길이를 적는다(표에 둘 다 적고, 사건에 이름 붙은 로봇에 표시). 받은 경로(마지막 `move_plan`) 전체 길이와, 관제가 그 순간 받은 경로를 쓸 수 있었는지(`_nav_plan`)도 적는다. 기록에 남은 줄이 재생 출력과 하나라도 다르면 길이를 내지 않고 "재생 다름"으로 적는다. 기록에 남은 줄의 사건만 센다.
  - 스크립트 확인: 헤드리스 d2 seed 64(켬) 기록에서 12-03 d2 분석과 같은 값을 냈다(90.1 s 2.405 · 2.405 m, 170.9 s 2.395 · 2.118 m).
- 운반 로봇 막힘 시작 수: 관제 기록에서 운반 로봇의 막힘 사건(`BLOCKED`, `BLOCKED_WAIT`, `BLOCK_CONFIRMED`, `ZONE_MARKED_BLOCKED`) 가운데, 같은 로봇의 막힘 사건이 앞 10 s 안에 없던 것의 수. 코드별 사건 수도 적는다.
- 그 밖: 실시간 비, 판 길이(시뮬 s), `CLEAN_YIELD` 수, WARN · ERROR 사건 수, 받은 경로 메시지 수.

## 5. 하지 않는 것

main 병합, 팀 레포 push, 로봇 배포, Drive 수정, 안전 검사 풀기, 결과를 본 뒤 기준 바꾸기.
