# E1. 12-03 실물 bag으로 "장애물 옆 멈칫" 가설 확인 (12-04 아침, 집 PC)

- 자료: `exp/mppi-0b6-2026-12-03`의 `results/2026-12-03/mppi_0b6/real_plan/robot/1203_g_order3/`(pode2 로봇 bag, `G` 묶음, 주문 판 3, 사용자가 중간에 장애물을 하나 둔 판)과 `runs/fleet_1203_g_order3.jsonl`(관제 기록). bag은 저장소에서 zstd로 압축돼 있어 `uv run --with zstandard`로 풀었다.
- 도구: `scripts/e1_analyze.py`(0.25 s 간격 시간표), `scripts/e1_more.py`(창 동안 같은 자리에 머문 점 덩어리, 전체 해상도 후진 명령, 진행 방향 앞 띠의 costmap 값). 출력: `out/summary.txt`, `out/timeline.jsonl`, `out/more.txt`.
- 지도: 실물 1 cm 지도 `tools/real_pode/maps/arena_v7_fine.yaml`. "지도에 없는 점"은 막힌 칸에서 0.05 m 넘게 떨어진 scan 점이다(AMCL 오차 몫). 레이저 틀은 bag의 `tf_static`대로 base_footprint에서 (−0.017, 0, π)이다(실물 rplidar는 뒤로 돌려 달려 있다).
- 시계: 관제 `LOCAL_YIELD wait` 시각과 bag의 pode_fsm `RECOVERING` 시작이 0.1 s 안으로 맞는다(935.3 대 935.2 등, 아래 시각은 1796294900 s를 뺀 값).

## 1. 장면

- 주문 마지막 판의 Nav2 goal 다리 "O_OUT → E-1"(관제 `SEGMENT_DONE` 930.4 → 949.0, controller는 `G` = MPPI L1 + 지연 보상, RotationShim 있음)에서 관제 사건 `LOCAL_YIELD wait`가 세 번 났다(35.3 · 40.7 · 43.7 s). 다른 다리에는 없다.
- [확정] `LOCAL_YIELD wait` 세 번은 모두 pode_fsm 상태 `RECOVERING`(35.2~35.6, 40.6~42.0, 43.6~44.6 s)이다. 관제는 이것을 LOCAL_YIELD로 적는다.
- 창(30~49 s) 동안 같은 자리에 머문 "지도에 없는 점" 덩어리(scan의 30 % 넘게 본 2.5 cm 칸): (0.06~0.16, 0.36~0.44)의 덩어리(가장 많이 본 칸 1452번)와 (0.44~0.46, 0.06~0.11)의 덩어리, 그 밖 먼 칸 몇 개. [추측] 앞의 것이 사용자가 둔 상자다(자리를 기록하지 못했으므로 확정할 수 없다). 뒤의 것은 다른 물체이거나 지도와 실제의 차이다.

## 2. 가설별

| 가설 | 판정 | 근거 |
|---|---|---|
| (1) 전역 경로가 장애물에 바짝 붙음 | **[확정]** | 그 다리의 Nav2 `/plan` 18개가 덩어리 칸 중심에서 0.064~0.113 m를 지난다(`out/more.txt`). 몸 반폭 0.056 m, 원형 반지름 0.085 m보다 가깝거나 비슷하다. NavFn은 원형 패딩 비용을 피하되 칸이 막히지 않으면 그대로 지나간다 |
| (2) 그 경로가 국소 costmap 위험 칸을 지나 pode_fsm 막힘 판정(LOCAL_YIELD)이 걸림 | **다름: pode_fsm은 결과를 적을 뿐이다** | [확정] 이 다리는 Nav2 goal(nav_goal) 구간이다. 그 구간에서 pode_fsm은 costmap을 보지 않고, 진행 없이 `block_report_s`(1.0 s)가 지나면 정체 대기(`local_wait_s`)를 시작한다(`pode_fsm/yield_nav.py:26-36`). 이것이 `RECOVERING`이고 관제의 `LOCAL_YIELD wait`다. 대기 동안 Nav2 goal은 취소되지 않고, 후진은 앞에 양보할 로봇이 있을 때만 한다(`_backs_up`, 같은 파일 50~55행). BT 복구에도 BackUp이 없다(`pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal*.xml` 머리 주석). [확정] RECOVERING 세 번 모두 바로 앞에 MPPI가 먼저 섰다(vx 0, 34.65~35.15 s, 37.9~40.4 s, 43.4 s). 그때 진행 방향 앞 0.04~0.30 m · 몸 폭 ±0.056 m 띠 안에 costmap 값 99(inscribed) 이상 칸이 14~79개, 100(치명)이 2~36개 있었다(34.0~37.0 s, 42.4~44.8 s). 그래서 멈칫은 Nav2(MPPI) 쪽 동작이고, pode_fsm은 그것을 정체로 적었다 |
| (3) MPPI `vx_min` −0.05로 살짝 후진 | **[추측] 맞음(강함)** | [확정] 다리 동안 cmd_vel 380개 중 후진(< −0.005)은 11개다: 7개는 두 번째 RECOVERING 동안(40.82~41.51 s, −0.02~−0.055 m/s), 4개는 E-1 도착 직전 48.84~48.99 s(정확히 −0.05 = `vx_min`, 상태 MOVING). [추측] 이 판은 로봇 한 대라 pode_fsm은 후진하지 않고(양보할 로봇 없음), BT에도 BackUp이 없으므로, 후진 명령은 계속 돌던 MPPI(`vx_min` −0.05)에서 나왔다. 명령 출처 표시가 bag에 없어 확정하지는 못했다 |

- 왜 MPPI가 섰는지(앞 띠의 치명 칸으로 MPPI 궤적이 모두 비싸졌는지, 학원 README가 적은 이 판 launch 로그의 "Optimizer fail to compute path" 8줄과 같은 때인지)는 launch 로그가 저장소에 없어 확인하지 못했다.
- 정리: NavFn 경로가 물체에 6~11 cm로 붙고, 로봇이 그 곁을 돌며 앞 띠에 치명 · inscribed 칸이 들어오면 MPPI가 서거나 `vx_min`으로 살짝 물러난다. pode_fsm은 1 s 뒤 그것을 정체(LOCAL_YIELD wait)로 적을 뿐 움직임을 바꾸지 않는다. 그래서 "옆에 공간이 있는데도 멈칫 · 후진"을 줄이는 손잡이는 pode_fsm 막힘 판정이 아니라 Nav2 쪽(전역 경로를 발자국으로 계획하는 Smac Lattice, MPPI `vx_min` 0 또는 비용 critic)이다 [추측].
- 코드 확인(footprint 트랙): pode_fsm의 follow_path 막힘 판정은 원형 8.5 cm가 아니라 경로 중심선 점이 99 칸(local 다각형 내접 반지름 0.040 m에서 나온 칸)에 드는지를 본다. 8.5 cm는 관제의 `footprint_radius_m`이다. 그래서 발자국 판정은 follow_path 구간에서 오히려 옆으로 더 넓게 본다.

## 3. 한계

- 장애물 자리 · 시각 기록이 없어 덩어리를 상자로 확정할 수 없다. 사용자 눈의 "두 번째 장애물"이 어느 덩어리인지도 확정할 수 없다.
- pode_fsm이 본 경로 표본, MPPI의 Optimizer fail 시각은 다시 만들지 않았다.
- 판 하나(다리 하나)다.

## 4. 다시 돌리는 법

1. bag과 관제 기록을 꺼낸다: `git show origin/exp/mppi-0b6-2026-12-03:results/2026-12-03/mppi_0b6/real_plan/robot/1203_g_order3/<파일>`로 `metadata.yaml`과 `.mcap.zst`를 한 폴더에 쓰고, `.mcap.zst`는 `uv run --no-project --with zstandard python -c "..."`로 `.mcap`으로 푼다. 관제 기록은 같은 브랜치의 `results/2026-12-03/mppi_0b6/real_plan/runs/fleet_1203_g_order3.jsonl`이다.
2. WSL에서 ROS 2 환경을 올린 뒤 `bash scripts/run.sh <bag 폴더> <관제 jsonl> <출력 폴더>`를 돌린다. 지도는 이 저장소의 `tools/real_pode/maps/arena_v7_fine.yaml`을 쓴다.
3. 출력은 `summary.txt`(장면 사건 · 상태 바뀜 · 후진 표본), `timeline.jsonl`(0.25 s 시간표), `more.txt`(머문 점 덩어리, 경로와 덩어리 거리, 전체 해상도 후진 명령, 앞 띠 costmap 값)이다. 이 폴더의 `out/`은 12-04 아침에 돌린 결과다.
