# E1. 12-03 실물 bag으로 "장애물 옆 멈칫" 가설 확인 (12-04 아침, 집 PC)

- 자료: `exp/mppi-0b6-2026-12-03`의 `results/2026-12-03/mppi_0b6/real_plan/robot/1203_g_order3/`(pode2 로봇 bag, `G` 묶음, 주문 판 3, 사용자가 중간에 장애물을 하나 둔 판)과 `runs/fleet_1203_g_order3.jsonl`(관제 기록). bag은 저장소에서 zstd로 압축돼 있어 `uv run --with zstandard`로 풀었다.
- 도구: `scripts/e1_analyze.py`(0.25 s 간격 시간표), `scripts/e1_more.py`(첫 판: 머문 점 덩어리, 전체 해상도 후진 명령, 앞 띠 costmap 값), `scripts/e1_fix.py`(고친 판: odom 틀 앞 띠, scan마다 한 번 센 덩어리, 명령 출처). 출력: `out/summary.txt`, `out/timeline.jsonl`, `out/more.txt`(첫 판), `out/fix.txt`(고친 판).
- 지도: 실물 1 cm 지도 `tools/real_pode/maps/arena_v7_fine.yaml`. "지도에 없는 점"은 막힌 칸에서 0.05 m 넘게 떨어진 scan 점이다(AMCL 오차 몫). 레이저 틀은 bag의 `tf_static`대로 base_footprint에서 (−0.017, 0, π)이다(실물 rplidar는 뒤로 돌려 달려 있다).
- 시계: 관제 `LOCAL_YIELD wait` 시각과 bag의 pode_fsm `RECOVERING` 시작이 0.1 s 안으로 맞는다(935.3 대 935.2 등, 아래 시각은 1796294900 s를 뺀 값).

## 0. 고친 기록 (먼저 읽을 것)

- 첫 판(커밋 `9aaa46b5`)은 Codex 검토(`d215c895..9aaa46b5`)에서 세 가지가 틀렸다. 이 판은 `scripts/e1_fix.py`(출력 `out/fix.txt`)로 다시 셌다. `out/more.txt`의 (a)~(c) 값은 첫 판 값이라 쓰지 않는다.
  1. 국소 costmap은 `odom` 틀인데(bag의 `header.frame_id` 380개 모두 `odom`) 첫 판은 map 틀 자세로 칸을 찾았다. 앞 띠 값이 틀렸다. 표본도 같은 칸을 여러 번 셌다.
  2. "머문 덩어리"는 scan 하나에 같은 칸으로 든 점을 여러 번 셌다. 이번에는 scan마다 칸을 한 번만 센다.
  3. "MPPI가 먼저 섰다"는 최종 `cmd_vel`의 vx = 0만 보고 쓴 문장이다. 명령 출처를 가르지 않았다. 이번에는 명령 시각 앞뒤 0.03 s 안에 `FollowPathMPPI_G/compute_ms`가 있는지로 가른다. RotationShim이 제자리에서 돌 때는 안쪽 controller를 부르지 않으므로 `compute_ms`가 나오지 않는다. 다만 `compute_ms`는 안쪽 호출이 끝난 뒤(예외로 끝나도) 나오고 명령 간격이 약 0.05 s라, 창 안에 있는지만 확정이고 그 명령의 출처는 [추측]이다(Codex 재검토).

## 1. 장면

- 주문 마지막 판의 Nav2 goal 다리 "O_OUT → E-1"(관제 `SEGMENT_DONE` 930.4 → 949.0, controller는 `G` = RotationShim → TimingShim → DelayCompShim → MPPI L1)에서 관제 사건 `LOCAL_YIELD wait`가 세 번 났다(35.3 · 40.7 · 43.7 s). 다른 다리에는 없다.
- [확정] `LOCAL_YIELD wait` 세 번은 모두 pode_fsm 상태 `RECOVERING`(35.2~35.6, 40.6~42.0, 43.6~44.6 s)이다. 관제는 이것을 LOCAL_YIELD로 적는다.
- [확정] 다리(30~49 s, scan 190개) 동안 scan의 30 % 넘게(scan마다 한 번) 본 "지도에 없는" 2.5 cm 칸은 12개다. (0.06~0.16, 0.36~0.44) 덩어리 9칸(가장 많이 본 칸 138 scan)과 (0.44~0.46, 0.06~0.11) 덩어리 3칸이다(`out/fix.txt` (b)). [추측] 앞의 것이 사용자가 둔 상자다(자리를 기록하지 못했으므로 확정할 수 없다). 뒤의 것은 다른 물체이거나 지도와 실제의 차이다.

## 2. 가설별

| 가설 | 판정 | 근거 |
|---|---|---|
| (1) 전역 경로가 장애물에 바짝 붙음 | **[확정]** | 그 다리의 Nav2 `/plan` 18개가 위 12칸의 칸 중심에서 0.073~0.113 m를 지난다(`out/fix.txt` (c)). 몸 반폭 0.056 m, 원형 반지름 0.085 m보다 가깝거나 비슷하다 |
| (2) 그 경로가 국소 costmap 위험 칸을 지나 pode_fsm 막힘 판정(LOCAL_YIELD)이 걸림 | **다름: pode_fsm은 정체를 적을 뿐이고, 멈칫의 주된 몫은 MPPI가 불리지 않은 제자리 회전이다** | [확정] 이 다리는 Nav2 goal(nav_goal) 구간이다. 그 구간에서 pode_fsm은 costmap을 보지 않고, 진행 없이 `block_report_s`(1.0 s)가 지나면 정체 대기를 시작한다(`pode_fsm/yield_nav.py:26-36`). 이것이 `RECOVERING`이다. 대기 동안 Nav2 goal은 취소되지 않고, 후진은 앞에 양보할 로봇이 있을 때만 한다(같은 파일 50~55행). BT 복구에도 BackUp이 없다. 명령 출처(`out/fix.txt` (d), 창 안 `compute_ms` 유무는 [확정], 출처 해석은 [추측 강함]): 첫 RECOVERING 앞에서는 MPPI가 vx 0.04~0.09로 느리게 가다가 34.63~35.2 s(0.6 s) 동안 창 안에 `compute_ms`가 없는 vx 0 회전 명령(\|w\| ≤ 0.19)이 나갔다. 둘째 앞에서는 37.9~40.6 s(2.7 s) 동안 `compute_ms`가 없는 제자리 회전 명령이 이어졌고, w가 −1.03에서 0을 지나 +0.49로 방향을 바꿨다. 셋째 앞에서는 MPPI가 후진(40.82~41.51 s)과 제자리 회전(41.1~41.5 s) 뒤 vx 0.012~0.014로 거의 섰다(43.4~43.6 s). [확정] 다리 명령 380개 가운데 203개(53 %)가 \|vx\| < 0.005이고 앞뒤 0.03 s 안에 `compute_ms`가 없는 명령이다((f)). 이 셈은 각속도를 보지 않아(`scripts/e1_fix.py:137`) w = 0인 정지 명령도 들어갈 수 있다(Codex 검토). [추측] 그 가운데 회전 명령은 RotationShim의 제자리 회전이다(이 controller 사슬에서 MPPI를 부르지 않고 명령을 내는 것은 RotationShim뿐이다). [확정] 국소 costmap(odom 틀) 진행 방향 앞 0.04~0.30 m · 반폭 0.056 m 띠(서로 다른 칸 59~67개)의 99 이상 칸 수는 30~37 s 동안 0~6개였고, 37.6 s 이후 표본은 10~46개(100은 2~24개)였다((a)). 첫 RECOVERING 시작(35.23 s) 직전 표본(35.21 s)은 4개(100은 0개)였다. 즉 첫 멈칫은 앞 띠의 위험 칸이 적을 때 났다 |
| (3) MPPI `vx_min` −0.05로 살짝 후진 | **일부 맞음** | [확정] 다리 동안 후진 명령(< −0.005) 11개 가운데 7개(40.82~41.51 s, −0.02~−0.055 m/s, 둘째 RECOVERING 동안)는 앞뒤 0.03 s 안에 `compute_ms`가 있다((e)). [추측 강함] 그 7개는 MPPI 쪽 명령이다. [추측] 크기가 `vx_min` −0.05 근처라 MPPI 하한에서 나온 후진이다(−0.055는 지연 보상 shim을 거친 값으로 본다). [확정] 나머지 4개(48.84~48.99 s, 정확히 −0.05, E-1 도착 직전, 상태 MOVING)는 0.03 s 안에 `compute_ms`가 없다. 출처는 가르지 못했다 |

- 이 판의 launch 로그(`launch_194619.log`)는 저장소에 없어, MPPI의 "Optimizer fail" 시각과 RotationShim 로그는 맞춰 보지 못했다.
- 정리 [추측]: NavFn 경로가 물체에 7~11 cm로 붙어 돌아가고, 그 경로 방향이 크게 꺾이는 곳에서 `compute_ms` 없는 제자리 회전(RotationShim으로 추정)이 길게 이어지거나 방향을 바꿨다. pode_fsm은 1 s 진행 없음을 정체(LOCAL_YIELD wait)로 적었을 뿐 움직임을 바꾸지 않았다. MPPI는 둘째 정체 동안 `vx_min` 근처로 살짝 물러났다. 그래서 "옆에 공간이 있는데도 멈칫 · 후진"을 줄이는 손잡이는 pode_fsm 막힘 판정이 아니라 Nav2 쪽이다 [추측]: 경로를 덜 꺾이게 하고 발자국으로 계획하는 Smac Lattice, RotationShim이 언제 끼어드는지(각도 문턱)와 넘김(D의 settle), MPPI `vx_min` 0.
- 코드 확인(footprint 트랙): pode_fsm의 follow_path 막힘 판정은 원형 8.5 cm가 아니라 경로 중심선 점이 99 칸(local 다각형 내접 반지름 0.040 m에서 나온 칸)에 드는지를 본다. 8.5 cm는 관제의 `footprint_radius_m`이다. 그래서 발자국 판정은 follow_path 구간에서 오히려 옆으로 더 넓게 본다.

## 3. 한계

- 장애물 자리 · 시각 기록이 없어 덩어리를 상자로 확정할 수 없다. 사용자 눈의 "두 번째 장애물"이 어느 덩어리인지도 확정할 수 없다.
- 명령 출처는 `compute_ms` 시각으로만 갈랐다. RotationShim의 상태를 직접 기록한 토픽은 없다.
- pode_fsm이 본 경로 표본, MPPI의 Optimizer fail 시각은 다시 만들지 않았다.
- 판 하나(다리 하나)다.

## 4. 다시 돌리는 법

1. bag과 관제 기록을 꺼낸다: `git show origin/exp/mppi-0b6-2026-12-03:results/2026-12-03/mppi_0b6/real_plan/robot/1203_g_order3/<파일>`로 `metadata.yaml`과 `.mcap.zst`를 한 폴더에 쓰고, `.mcap.zst`는 `uv run --no-project --with zstandard python -c "..."`로 `.mcap`으로 푼다. 관제 기록은 같은 브랜치의 `results/2026-12-03/mppi_0b6/real_plan/runs/fleet_1203_g_order3.jsonl`이다.
2. WSL에서 ROS 2 환경을 올린 뒤 `bash scripts/run.sh <bag 폴더> <관제 jsonl> <출력 폴더>`를 돌린다. 지도는 이 저장소의 `tools/real_pode/maps/arena_v7_fine.yaml`을 쓴다.
3. 출력은 `summary.txt`(장면 사건 · 상태 바뀜 · 후진 표본), `timeline.jsonl`(0.25 s 시간표), `more.txt`(첫 판 값, 쓰지 않음), `fix.txt`(고친 판: 덩어리, 경로 거리, 앞 띠, 명령 출처, 후진 출처)이다. `timeline.jsonl`의 `cost_*` 열도 map 틀로 찾은 첫 판 값이라 쓰지 않는다. 이 폴더의 `out/`은 12-04 아침에 돌린 결과다.
