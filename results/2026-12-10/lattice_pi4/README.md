# 라티스 Pi 4 계획 시간 측정 (2026-12-10, 학원, pode2)

판정 기준: [criteria.md](criteria.md) (측정 전 커밋 309d18e5). 요약 표 전체: [summary.md](summary.md).

## 조건

- 로봇 pode2(Pi 4), 몸 P-1 (0.12, 0.10, 북쪽), 로봇 소스 309d18e5(배포 전 ab591b4f, kit_check 같음).
- 바퀴는 움직이지 않았다: ComputePathToPose만 불렀고 Nav2 goal · 관제는 없었다. 다리 25개 × 20회 = 갈래마다 500회(`tools/real_pode/plan_time.py`, 시작점을 직접 줌).
- 갈래 순서: `navfn` → `lattice_noae_pad0` → `lattice_r005_noae_pad0`. 한 갈래씩 띄우고 내렸다. 측정 함수는 [lat_fn.sh](lat_fn.sh)(실행서 1.2절 함수 뒤에 source).
- 갈래마다 로봇 쪽 bag(`~/nav2fleet_real/bags/lat_<갈래>_*`, PC 사본 `~/real_1210/bags/`)과 CPU 기록(`cpu_lat_<갈래>.csv`)을 남겼다.
- bag과 CPU 기록은 `start.sh` 뒤에 켰다(실행서 `pode_ps`는 녹화기가 돌면 띄우기를 거부한다). 그래서 4절의 순서(기록 먼저)와 달리 시작 직후 몇 초의 bag · CPU · 온도 · 쓰로틀 표본이 없고, 아래 표의 CPU · 온도 최대는 기록을 켠 뒤부터 갈래를 내릴 때까지의 값이다.

## 결과

| 갈래 | 실패 다리 | 계획 시간 p50 / p95 / 최대 ms | planner_server 켜지는 시간 | 보드 CPU 평균 / 최대 | 온도 최대 | 쓰로틀 |
|---|---|---|---|---|---|---|
| navfn | 0 / 25 | 1.0 / 4.3 / 8.1 | 37 s | 84.7 / 100 % | 79.8 °C | 0x0 |
| lattice_noae_pad0 | 0 / 25 | 25.5 / 71.2 / 104.2 | 41 s | 86.9 / 100 % | 82.3 °C | 0x80000 11표본, 0x80008 1표본 |
| lattice_r005_noae_pad0 | 0 / 25 | 18.6 / 45.0 / 100.1 | 39 s | 85.5 / 100 % | 82.7 °C | 0x80000 73표본, 0x80008 6표본 |

- 판정: 라티스 두 갈래 모두 실패 다리 0, p95 ≤ 1 s → 기준대로 **"실물에서 계획 시간 문제없음"**.
- 켜지는 시간은 start.sh 바로 전부터 `ros2 lifecycle get`이 active를 볼 때까지(1 s 간격, ros2 명령 자체가 1 ~ 2 s 걸려 몇 초 단위로만 본다).
- 쓰로틀: 0x80008은 비트 3(온도 소프트 제한이 지금 걸림)과 비트 19(걸린 적 있음)다. 라티스 두 갈래에서 온도가 80 °C를 넘으며 소프트 제한이 걸렸다(로봇은 충전 중이었을 수 있다). 계획 시간은 그 상태에서 잰 값이다.
- 고른 설정 확인(`*_params.txt`): navfn은 `NavfnPlanner` · padding 0.01, 라티스 둘은 `SmacPlannerLattice` · rotation_penalty 0.5 · analytic_expansion_max_length 0.0 · padding 0.0, 조각 파일은 각각 `diff_r015_res0025.json` · `diff_r005_res0025.json`.
- 시작 기록 판정(`lat_*_pode2.log`, `tools/real_pode/start_judge.py`): 세 번 모두 G12 합격, G11 맞는 자리 합격(score 0.92).

## 못 잰 것

- 메모리: `ps -o rss= -p $(pgrep -f component_container | head -1)`가 세 갈래 모두 13312 kB로 같았다. CPU 기록기를 `--match component_container`로 띄워 그 명령 줄을 가진 다른 프로세스(bash)가 먼저 잡힌 것으로 보여, Nav2 컨테이너의 메모리가 아니다. 메모리 값은 없다.
