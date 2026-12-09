# Lattice 2차 Gazebo (2026-12-09 저녁)

RPP + NavFn(실물 지금 설정) 대 RPP + Lattice `lattice_noae_pad0`(2차 후보 고르기에서 고른 설정)을 짧은 장면 셋에서 장면마다 5판씩 돌린다. 판 기준은 [criteria_gz.md](criteria_gz.md)이고, 판 전에 커밋했다.

## 파일

- `make_scenes.py`: `scenes/*.yaml`(nav_bench 설정 사본, 출발 · 도착은 헤드리스 25 다리 자세)을 만든다.
- `run_gz.sh OUT`: 장면 셋 x 설정 둘을 launch 여섯 번으로 돌린다. launch마다 두 잠금을 잡고 놓는다. `OUT/HOLD`가 있으면 새 launch를 시작하지 않는다.
- `gz_summary.py OUT`: 칸마다 판정 · 기록 표와 장면마다 두 설정을 나란히 둔 궤적 그림(`OUT/plots/*.png`)을 낸다.
- `test_gz_tools.py`: ROS 없이 도는 시험이다(장면, 판정 규칙, 목표 근처 기록, 그림, 가짜 bench로 사슬).
- `runs/`: 12-10 판 기록(칸마다 `legs/*.json` · `done` · `bench.out` · `runs.txt`, 사슬 기록 `runs/runs.txt`). `summary.md` · `plots/`: 그 판의 요약과 그림.

## 돌리는 법 (이 PC, 이 브랜치 빌드 뒤)

```bash
B=~/gg_build/lattice-1209   # colcon build --packages-up-to fleet_gz_sim 결과
WAIT_PIDS="<앞 차례 사슬 pid>" bash results/2026-12-09/lattice_gz/run_gz.sh ~/gz_runs/lattice_gz_2026-12-09
```

시뮬 launch는 `one_pode.launch.py`의 새 인자 `global_planner` · `global_footprint` · `global_footprint_padding` · `lattice_analytic_expansion`으로 설정을 받는다. 기본값은 nav2.launch.py와 같아서(NavFn, 사각형 몸, padding 파일 값, 해석적 확장 켬) 인자를 주지 않으면 전과 같다.

## 결과 (12-10 00:11 ~ 00:29, 빌드 460d0a7c, 도메인 75)

**B(Lattice `lattice_noae_pad0`) 판정: 실패.** `oo_oi`(O_OUT→O_IN) 칸의 5판 가운데 1판(repeat 1)이 10 s 멈춤을 어겼다. B의 나머지 두 칸과 NavFn 세 칸은 모두 통과했다. 30판 모두 유효했다(시작 자세 0.03 m · 5° 안, rtf 최소 1.00, 참값 빈 곳 0.2 s 안). 불완전 launch · 접촉 · 다시 보냄은 0이다.

| 장면 | 설정 | launch 끝 | 판(유효) | 성공 | 접촉 판 | 10 s 멈춤 | 판정 | 시간 s 평균 | 실제 길이 m 평균 | 첫 계획 길이 m 평균 | 목표 근처 s 평균 | 근처 제자리 회전 s 평균 | 근처 wz 부호 바뀜 평균 | 끝 방향 오차 ° 평균 | rtf 최소 | 다시 보냄 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| O_OUT→O_IN | RPP + NavFn | 예 | 5(5) | 5 | 0 | 0 | 통과 | 6.5 | 0.278 | 0.315 | 5.1 | 2.9 | 1.6 | 3.6 | 1.00 | 0 |
| O_OUT→O_IN | RPP + Lattice(해석적 확장 끔, pad 0) | 예 | 5(5) | 5 | 0 | 1 | 실패 | 20.6 | 0.888 | 0.629 | 2.8 | 0.6 | 2.4 | 8.6 | 1.00 | 0 |
| M_E→Q2 | RPP + NavFn | 예 | 5(5) | 5 | 0 | 0 | 통과 | 8.4 | 0.366 | 0.436 | 4.7 | 2.6 | 1.8 | 4.6 | 1.00 | 0 |
| M_E→Q2 | RPP + Lattice(해석적 확장 끔, pad 0) | 예 | 5(5) | 5 | 0 | 0 | 통과 | 8.8 | 0.348 | 0.427 | 5.8 | 3.5 | 4.0 | 4.8 | 1.00 | 0 |
| O_IN→M_E | RPP + NavFn | 예 | 5(5) | 5 | 0 | 0 | 통과 | 13.0 | 1.126 | 1.207 | 2.0 | 0.1 | 1.6 | 5.7 | 1.00 | 0 |
| O_IN→M_E | RPP + Lattice(해석적 확장 끔, pad 0) | 예 | 5(5) | 5 | 0 | 0 | 통과 | 16.6 | 1.118 | 1.168 | 2.2 | 0.4 | 2.6 | 3.2 | 1.00 | 0 |

- 표와 판정: [summary.md](summary.md). 다시 내기: `python3 gz_summary.py runs` (판 기록 `runs/<장면>__<설정>/legs/*.json`, 그림은 `runs/plots/`에 다시 그린다).
- 그림(장면마다 두 설정을 나란히, 파랑 = 모든 판, 빨강 = 대표 판, 검은 점선 = 대표 판 첫 계획): [plots/oo_oi.png](plots/oo_oi.png), [plots/me_q2.png](plots/me_q2.png), [plots/oi_me.png](plots/oi_me.png).

### 멈춘 판 진단 (기준 밖)

`oo_oi` B repeat 1(`runs/oo_oi__lattice_noae_pad0/legs/oo_oi_FollowPathGoal_1.json`):

- 판 시작 12.1 ~ 22.1 s 동안 로봇이 (0.529, 0.390) 근처 5 cm 안에 머물렀다. 목표 O_IN (0.49, 0.625)에서 남쪽으로 0.24 m 떨어진 자리다.
- 그동안 명령은 거의 늘 vx 0, wz ±1.0 rad/s였다. RPP(`FollowPathGoal`, RotationShim 없음)의 제자리 방향 맞추기(`use_rotate_to_heading`, 1.0 rad/s)로 보인다. 방향은 73°에서 시계 방향으로 −80°(15.7 s)를 지나 140°(18.9 s)까지 돌았다가, 반시계 방향으로 되돌아 −102°(21.6 s)에서야 앞으로 나갔다. 누적 회전은 459°다.
- 기록된 계획(`/plan`, 1 s마다)은 매번 남쪽(y 0.20 ~ 0.32까지)으로 내려갔다가 목표로 돌아가는 고리였다(길이 0.45 ~ 0.71 m, 직선 거리는 0.24 m). 로봇 위치에서 0.10 m 앞 점의 방향은 13.0 ~ 21.6 s 내내 −84° ~ −104°로 거의 같았다. 그런데 로봇은 15.7 s에 그 방향을 맞춘 뒤에도 130°쯤 더 돌았다가 되돌아왔다. 즉 로봇은 `/plan`의 방향을 따르지 않았다.
- 원인은 확정하지 못했다. 컨트롤러가 실제로 따라간 길은 길 유지 노드(`pode_plan_keep`, 시뮬 기본 켬)가 돌려준 `plan_kept`인데, bench는 `/plan`만 기록하고 launch 기록은 warn 수준이라 길 유지 판단 줄(`kept the route` · `changed the route`)도 남지 않았다.
- 후보 [추측]: 길 유지 노드 README의 "한계"에 적힌 대로, 남은 길을 가장 가까운 꼭짓점부터 자르므로 "가까이 되돌아오는 경로에서는 다른 쪽 구간을 고를 수 있다". B의 고리 경로가 바로 그런 모양이다. 고리가 생기는 까닭은 B의 움직임 조각 최소 회전 반지름(0.15 m)이다.
- 다른 판도 같은 모양이다. B는 5판 모두 남쪽 고리로 갔고(평균 0.888 m, NavFn 0.278 m), repeat 0에서도 목표 앞에서 0.753 m짜리 고리 계획이 한 번 나왔다.
- 헤드리스 결과와 맞는다. 이 다리는 B가 NavFn보다 0.1 m 넘게 긴 하나뿐인 다리이고(0.622 / 0.315 m), 벌점을 바꿔도 고쳐지지 않으며 반지름 0.05 m 조각만 고쳤다(`../lattice_prep/README.md` 진단).

### 기록만 한 것

- `oo_oi`: B 평균 20.6 s · 0.888 m, NavFn 6.5 s · 0.278 m. 끝 방향 오차 8.6° / 3.6°.
- `me_q2`: B 8.8 s · 0.348 m, NavFn 8.4 s · 0.366 m. 목표 근처 wz 부호 바뀜 4.0 / 1.8번, 근처 제자리 회전 3.5 / 2.6 s.
- `oi_me`: B 16.6 s · 1.118 m, NavFn 13.0 s · 1.126 m. 길이는 같고 시간은 B가 3.6 s 길다.

### 판 진행

- 사슬 첫 시도(12-09 17:07부터 대기)는 빌드 전에 설치를 source해서 `fleet_gz_sim` 경로가 환경에 없었다. 설치 확인이 launch 전에 멈췄고(12-10 00:10, Gazebo를 띄우지 않음), 빌드가 끝난 뒤 다시 띄웠다(00:11). launch 전에 멈췄으므로 불완전 launch로 세지 않는다. 기록은 `runs/runs.txt`.
- bench 출력의 `resets`(칸마다 3 ~ 5)는 판 시작 자세가 0.03 m · 5° 밖이라 Gazebo에서 옮긴 수다(`replaced`). Nav2 되돌아가기 실패는 0이다.
- 빌드 뒤 시뮬 연결 시험(`test_one_pode_wiring.py`, `test_launch_wiring.py`)은 144개 모두 통과했다.
- 알려진 한계: 접촉은 30 Hz 참값 표본에서만 잰다(빈 곳 한도 0.2 s). 0.12 m/s에서 0.2 s에 2.4 cm를 움직이므로 아주 짧은 접촉은 놓칠 수 있다.

### 판 뒤

- B가 실패했으므로 기준의 "판 뒤" 절대로 실물 짧은 판 순서는 문서 4절에 넣지 않았다. 배포하지 않았다.
- 제안(사용자가 정함):
  1. 실물 전역 계획기는 NavFn 그대로 둔다. Lattice 갈래는 기본 꺼짐 그대로 브랜치에 둔다.
  2. Lattice를 더 보려면 먼저 멈춘 까닭을 확정한다. bench가 `plan_kept`도 기록하게 하고, `oo_oi` B 칸을 `plan_keep:=true` · `false`로 나란히 돌린다(진단 판, 판정 아님).
  3. 그 뒤 3차로 반지름 0.05 m 조각 갈래를 같은 장면 셋으로 돌린다. 헤드리스에서 O_OUT→O_IN 고리를 없앤 유일한 방법이지만, 다른 여섯 다리가 0.1 ~ 0.25 m 늘어나는 것도 헤드리스에서 봤다.
  4. 문서 4절의 Pi 4 측정은 2 · 3을 할 때만 뜻이 있다.
