# Gazebo 동시 2개 시험 기준 (2026-12-05, 집 PC, 판 전 커밋)

주말 계획 Gazebo 줄 0번이다. 이 파일은 판을 돌리기 전에 커밋한다. 결과를 본 뒤 고치지 않는다.

## 1. 판

- 칸: 넘김 정착 칸과 같은 설정(`exp/mppi-settle-2026-12-04`의 `run_settle.sh` 값)으로 `tools/nav_bench/tune_cell.sh`를 돈다.
  - 장면 `oe3`(to_e3 · to_oout), controller `FollowPathMPPI_G` 하나, 3판(6구간).
  - 덮어쓰기 `sim/fleet_gz_sim/nav_overrides/mppi_settle.yaml`, 응답 `v_delay=0.03,v_tau=0.065,w_delay=0.03,w_tau=0.072`, `ODOM_HZ=30`, `ANGULAR_ACCEL=20`, bag 녹화 켬(정착 칸과 같은 정규식).
  - 작업 폴더 `wt/n5-settle`(`eb6b6da3`), 빌드 `~/gg_build/n5_settle2`.
- 순서: (1) 혼자 1번(도메인 81) → (2) 동시 1번: 도메인 81과 82를 같이 띄운다. `GZ_PARTITION`은 `run_bench.sh`가 프로세스마다 `nav_bench_<pid>_<장면>`으로 따로 준다.
- 무거운 실행 잠금(`.heavy_run.lock`)은 이 시험 전체 동안 주 세션이 쥔다. 판 스크립트의 잠금은 끈다(`TUNE_LOCK=`).
- 판 동안 이 PC에서 다른 colcon 빌드 · 시험을 돌리지 않는다.

## 2. 판정

- 실시간 비: 구간마다 (sim 끝 − sim 시작) / 벽시계 시간. 판정은 **구간 최소값**으로 한다.
- MPPI compute p95: 그 판의 모든 구간에서 `FollowPathMPPI_G`의 compute 표본(TimingShim, ms)을 모아 낸 p95.
- **"2개 가능"**: 아래 셋을 모두 채울 때.
  1. 동시 판 두 개 모두 구간 최소 실시간 비 ≥ 0.95
  2. 동시 판 두 개 모두 compute p95 ≤ 혼자 판 p95 × 1.10
  3. 모든 판에서 6구간이 모두 기록됨(빠진 구간이 있으면 "판정 못 함")
- 혼자 판의 구간 최소 실시간 비가 0.95 밑이면 동시 판과 상관없이 "2개 불가"로 적는다.
- 하나라도 못 채우면 "2개 불가": 주말 Gazebo 줄은 한 번에 하나만 돈다.
- "2개 가능"이어도 MPPI 비교 칸은 혼자 돈다(주말 계획).

## 3. 정한 것

- 계획의 "실시간 비 0.95 이상"을 구간 최소값으로 읽었다(평균보다 엄격하다).
- bag 녹화를 켰다. 실제 비교 칸과 같은 부하에서 재려는 것이다.
- 판 수 3판(6구간)은 30분 안에 끝내려고 정했다.
