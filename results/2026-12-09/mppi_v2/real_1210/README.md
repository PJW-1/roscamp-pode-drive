# 실물 MPPI 멈칫 나누기: 12-10 A3f · A3g, 12-14 A3g 재확인 (판정 밖, 사용자 지시 12-10 20:3x)

실물 판정 판 두 개(`1210_navfn_a3f_abba`, `1210_navfn_a3f_once`)의 bag · 구간 CSV · launch 로그 · CPU 기록을 읽기만 해서 셌다. 실물 기록 폴더(`~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real`, 브랜치 `exp/mppi-a3-real-2026-12-10` f285bdd0)는 고치지 않았다. 결론과 해석은 `docs/mppi_summary_2026-12-10.md`에 있다.

## 파일

- `stall_split.py`: 나누는 도구. `stall_split.md` · `stall_split.json`을 쓴다.
- `cell_summary_f285bdd0.py`: 실물 판 요약 도구 사본(f285bdd0 그대로). 구간 창 · 넘김 · 지나침 · turn_s · 자세 계산을 이 사본에서 그대로 부른다.
- `overshoot_bound.py`: 넘김마다 판정 정의 지나침을 넘김 뒤 1.5 s 몸 회전으로 묶은 상한과 되돌아 돈 양(머리 방향을 바꾼 양, 지나침의 상한도 하한도 아닌 참고 값)을 쓴다(`stall_split.json`을 읽고 bag에서 자세를 다시 읽는다). 12-14 표는 `a3g_1214_bound/`.
- `test_stall_split.py`: 단위 시험(`python3 -m pytest -q test_stall_split.py`, 14개).

## 정의 (12-02 실물 분석 `rotshim_timeline.py`와 같음)

- 명령 가르기: cmd_vel 바로 앞 15 ms 안에 MPPI `compute_ms`가 있으면 mppi, 아니고 v = 0 · w ≠ 0이면 rot, v = w = 0이면 zero. 실물 Nav2에는 velocity smoother가 없어서 MPPI 구간의 rot는 RotationShim이 낸 명령이다. RPP(`FollowPathGoal`)는 RotationShim 없이 RPP 혼자 돌고(`pode_avoidance/params/avoidance.yaml`), RPP 구간의 rot는 RPP 자신의 제자리 회전이다.
- (a) 회전 조각(0.15 s 안 간격으로 이음)의 분류: 시작 때 goal까지 0.10 m 안이면 goal 방향, 아니고 시작 전 0.3 s 안에 `plan_kept`가 왔으면 새 경로(구간 첫 경로면 첫, 아니면 중간), 나머지는 그 밖이다. 각도는 그 경로와 도착 + 0.05 s 자세로 다시 잰 shim 각도다.
- 조각(회전 · 후진)은 구간 창(goal 처음 상태 ~ 끝 상태) 안 명령만으로 만든다. 창 밖 명령은 잇지도 세지도 않는다.
- 새 경로 도착표: "그때 이미 회전 중"은 도착 시각이 어느 shim 회전 조각의 첫 명령 ~ 마지막 명령 사이(양 끝 포함)에 있는 경우다. "0.3 s 안 회전 시작"은 같은 구간 안에서 도착 시각(같은 시각 포함) 뒤 0.3 s 안에 shim 회전 조각이 시작한 경우다.
- 넘김마다 앞 회전: `cell_summary.find_handoffs`와 같은 규칙으로 넘김과 그 넘김을 만든 조각(v = 0, w ≠ 0, MPPI 명령이어도 포함)을 명령 인덱스로 함께 뽑는다. 그 조각이 구간 시작 전에 시작했으면 "구간 앞 회전", shim 명령이 하나도 없으면 "MPPI v = 0 회전"으로 적는다.
- (b) 후진: v < −0.005 m/s 명령을 이은 조각이다. v < 0인 명령 수도 따로 센다. 카트까지 거리는 발자국 다각형과 카트 상자(`cell_summary` 방식) 사이 거리이고, scan 최소 거리는 벽 · 장애물 · 카트를 가리지 않은 가장 가까운 점이다.
- (c) 주기 놓침: launch 로그의 `controller_server ... Control loop missed its desired rate` 줄이다. CPU는 그 초의 보드 CPU다. CPU 기록 시각 0은 녹화기 `Recording...` + 1.0 s로 추정했다(±2 s 안팎: 두 판 모두 container가 CPU 기록에 처음 나온 초와 container 첫 launch 줄 사이가 10.3 · 10.4 s로 같았다).
- MPPI가 몰 때 머리 방향 차이: mppi 명령(v ≥ 0.05, goal 0.15 m 밖)마다 최근 `plan_kept`와 그 시각 자세로 잰 shim 각도의 크기다.
- 지나침: `cell_summary.leg_overshoots` 그대로다(판정 정의). 표의 "참고 정의"는 판정에 쓰지 않는 비교값이다. 경로 첫 점 기준 표본점 대신, 로봇에 가장 가까운 경로 점에서 경로를 따라 0.15 m 앞 점을 쓴다.

## 다시 돌리기 · A3g와 나란히

```bash
source /opt/ros/jazzy/setup.bash
R=~/ros2camp/wt/mppi-a3-real-1210/results/2026-12-10/mppi_a3_real
cd ~/ros2camp/wt/mppi-v2-1209/results/2026-12-09/mppi_v2/real_1210
python3 stall_split.py --root $R \
  --run 1210_navfn_a3f_abba robot/launch_195107.log \
  --run 1210_navfn_a3f_once robot/launch_200809.log \
  --out .
# A3g 판정 바퀴(12-10 20:44, 실물 세션 4e5b70bf): 세 번째 값 = controller 이름, 판정에서 뺀 구간은 --exclude
python3 stall_split.py --root $R \
  --run 1210_navfn_a3g_abba robot/launch_204454.log FollowPathMPPI_G_settle_A3_e_f_g \
  --exclude 1210_navfn_a3g_abba:9,10,11,12 \
  --out a3g

# 12-14 A3g 재확인(실물 세션 기록 ~/real_1214/step2/README.md): 판마다 따로, 그다음 지나침 상한
C=FollowPathMPPI_G_settle_A3_e_f_g
python3 stall_split.py --root $R --run 1214_navfn_a3g_abba robot/launch_115516.log $C --out a3g_1214
python3 stall_split.py --root $R --run 1214_navfn_a3g_abba_rs robot/launch_122008.log $C --out a3g_1214_rs
python3 overshoot_bound.py --root $R --run 1214_navfn_a3g_abba a3g_1214 --run 1214_navfn_a3g_abba_rs a3g_1214_rs --out a3g_1214_bound
```

- 판마다 따로 돌린다. 여러 판을 한 번에 주면 같은 controller(특히 RPP `FollowPathGoal`)의 구간이 한 줄로 합쳐진다.
- 원자료(12-10 bag 423 MB, 12-14 bag 두 판 약 210 MB, 로그, CPU 기록)는 실물 세션 worktree에서 git 밖(`robot/` · `runs/`)에 있어 학원 PC에만 있다. 집 PC에서 다시 돌리려면 그 두 폴더를 같은 자리로 복사한다. 결과 표(`stall_split.md` · `a3g/` · `a3g_1214/` · `a3g_1214_rs/` · `a3g_1214_bound/`)와 JSON은 git에 있다.

- 구간 CSV(`runs/legs_<TAG>.csv`)의 줄 수와 bag의 goal 수가 다르면 `cell_summary.map_legs`가 멈춘다(짝짓지 않음).
- launch 로그는 판마다 실물 세션 `runs/launch_<TAG>_navfn.txt`에 적힌 경로의 것을 쓴다.
