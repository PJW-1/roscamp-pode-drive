# 12-12 새벽 H4 세 판: 왜 병합 관문을 못 넘었나

- 돌린 트리: 83d4875f5(`test/team-sync-h4-2026-12-12` = 개인 main a3b81e005 + 팀 dev 동기화 + Gazebo 도크 대역 고침 1284ed4ed),
  빌드 `~/gg_build/s1211/g4/src`, 판 폴더 WSL `~/gz_runs/s1212h4/`(04:20 ~ 04:48).
- 이 기록은 판 자료를 읽기만 했다. Gazebo · launch · 빌드는 돌리지 않았고 무거운 실행 잠금도 잡지 않았다.
- 종합 판정 `FAIL`(`data/g4_verdict.json`): 2판은 `h4:wall_shelf_gap_over_0`, 3판은 도크 판정 못 함("dock.json missing or not PASS/FAIL").
  세 판 다 지킨 판정은 없다(1판만 사유 없음).

## 세 판

| 판 | 판정 사유(g4_queue) | O_IN 앞 청소 로봇 s | 벽 · 진열대 최소 틈 m (누가 · 언제) | 실시간 비 | 출고 | 끝(판 시작 뒤 벽시계 s, run_meta) |
|---|---|---|---|---|---|---|
| 1_on | 없음(합격) | 65.6 | 0.0256 (pode2 벽, 279.5 s) | 1.0 | 8/8 | summary.json 393 s |
| 2_on | `h4:wall_shelf_gap_over_0` | 36.2 | **0.0** (pode3 진열대, 266.44 s) | 1.0 | 8/8 | summary.json 381 s |
| 3_on | 판정 못 함: dock.json 없음 | 68.4 | 0.024 (pode2 벽, 64.6 s) | 1.0 | 8/8 | summary.json 없음, 573 s에 끊음 |

O_IN 합 170.2 s(≤ 274.5 합격). 판 전체 로봇 사이 접촉 0(세 판), pode_fsm 죽음 0, 모든 로봇 IDLE 세 판 다 합격(`data/h4_judge.jsonl`).

## 원인 1: 2판 틈 0.0 = 청소 로봇이 붙어 선 자리에서 제자리 돌다 뒤 모서리가 진열대에 2 mm 들어감

- [확정] 누가 · 언제 · 어디: pode3(청소 로봇), 시뮬 266.40 ~ 266.83 s(참 자세 표본 13개). 참 자세 (1.3081, 0.2815 ~ 0.2823),
  방향 −50.4° → −74.9°로 제자리 회전. 걸린 사각형은 남쪽 진열대 동쪽 토막 `site.shelves[2]` = (1.264, 0.364, 1.574, 0.404)의
  남쪽 면 y 0.364다. 판정기가 낸 값 `shelf 0.0, t 266.44, pode3`를 아래 재계산이 그대로 낸다(`data/recompute_gaps.out`).
- [확정] 하던 일(`data/run2_pode3_239_270.txt`): 239.8 s `CLEAN_YIELD tucks in for pode1 at (1.341, 0.278)` — 남쪽 통로에서
  pode1 길을 비켜 진열대 쪽 면에 붙어 섬(clean_tuck). 그 뒤 IDLE로 (1.309, 0.272, −0.064 rad)[관제가 받은 AMCL 자세]에 서 있다가
  265.3 s `CLEAN_SENT line 12`(MoveCmd, 경로 첫 점 방향 −1.461 rad)로 남쪽으로 돌며 출발했다. 도킹 · 주차(PARK_DOCK) · 대역(stand-in)과 무관하다:
  이때 pode3에 간 명령은 Nav2 MoveCmd이고 DockCmd가 없다.
- [확정] 판정기가 재는 법: `h4_judge.py:103`은 `analyze_h4.analyze` → `analyze_gz.gaps`(`results/2026-12-02/cleaner_v7_stuck/gz/analyze_gz.py:71-105`)의
  wall · shelf 중 작은 값을 쓴다. 몸은 `fleet_core.coverage.FOOTPRINT` 14점 다각형(Nav2 local 발자국과 같은 모양, 회전 중심에서
  가장 먼 점은 뒤 모서리 (−0.076, ±0.037), 0.0845 m)을 참 자세(bag `/<pode>/sim/truth`)에 놓는다. 벽은 `SITE.bounds()` (0, 0, 1.98, 0.98)까지
  부호 있는 거리(`:90`, 넘으면 음수), 진열대는 `SITE.shelves` 다섯 사각형과의 변 대 변 거리 `poly_gap`(`:96`, 로봇 중심이 사각형 ±0.15 안일 때만).
  `seg_gap`은 두 변이 엇갈리면 0.0을 돌려준다(`:57-58`). 그래서 진열대 틈은 0 아래로 내려가지 않는다. 0.0은 겹침을 0으로 자른 값이다.
  표본은 pode1 시계로 하나 걸러(`[::2]`) 다른 로봇은 그 시각 직전 표본을 쓴다. 판정은 `w <= 0`이면 불합격(`h4_judge.py:159`).
- [확정] 정확한 맞닿음이 아니라 겹침이다: 같은 함수로 모든 표본을 다시 재면 13 표본이 0.0이고, 몸 꼭짓점이 사각형 안으로 들어간
  깊이가 0.4 ~ 2.0 mm(가장 깊을 때 266.62 s, 방향 −62.5°)다(`recompute_gaps.py`, `data/recompute_gaps.out`).
- [확정, 계산] 기하: 붙어 서는 자리는 몸 옆면과 진열대 면 사이 `clean_tuck_clear_m` 0.03(`fleet_params.yaml:123`) + 몸 반폭 0.056
  (`tuck.py:20`) = 면에서 0.086 m 떨어진 y 0.278이다. 제자리 회전 때 뒤 모서리는 0.0845 m까지 나가므로 계획 자리에서도 여유가 1.5 mm뿐이다.
  참 자세는 붙어 선 자리보다 4.3 mm 북쪽(0.2823, 면까지 0.0817)이었고, 뒤 왼쪽 모서리(몸 기준 154°)가 정북을 가리키는
  방향 −64°에서 가장 깊었다(계산 2.8 mm, 표본 2.0 mm). AMCL은 y 0.272로 참보다 1 cm 남쪽을 보고 있었다.
- [추측] 붙어 서기 여유 0.03은 통로와 나란히 선 몸의 옆면 기준이라 떠날 때의 제자리 회전(뒤 모서리)을 덮지 못한다. 그래서 위치 오차 몇 mm면 겹친다.
  Gazebo 충돌 모형이 실제로 진열대에 닿았는지(contact 센서 · 진열대 움직임)는 보지 않았다. 판정기 발자국 다각형 기준의 겹침이다.
- [확정] 1판 · 3판에는 붙어 서기(`tucks in`)가 없었다(fleet_record 검색 0건, 2판 2건: 168.5 s (0.961, 0.278), 239.8 s (1.341, 0.278)).
  그 두 판 pode3 진열대 최소 틈은 0.0293 · 0.0393 m다.
- c_records(대역 주차 틈)와 같은가: 다르다. [확정] c_records C2는 1284ed4ed 대역이 P-1에 주차할 때 칸막이 [0.24, 0, 0.26, 0.10] 위 끝을
  후진 · 회전하며 지나는 틈(사각형 모형 1.0 ~ 2.8 cm, 겹침 없음)이고, 이번은 청소 로봇이 남쪽 진열대 동쪽 토막 아래에 붙어 섰다가
  Nav2로 제자리 도는 때다. 공통점은 뒤 모서리(0.0845 ~ 0.0944 m)가 가장 먼저 닿는다는 기하뿐이다.
- 누구 코드인가: [확정] 붙어 서기 자리 계산(`pc/fleet_core/fleet_core/tuck.py`)과 매개변수는 a3b81e005 → 83d4875f5에서 바뀌지 않았다
  (`git diff --stat`에 tuck.py · pode/ 없음, cleaning.py는 도크 앞 자리 노드를 빼는 4줄만, fleet_map_v7.yaml 변경은 W · O · P-n 도크 자리와
  도크 앞 경로뿐이고 진열대 · GAP_S 둘레는 그대로). 그래서 겹침의 직접 원인은 개인 청소 로봇 코드(붙어 서기)의 여유다.
  [추측 · 미확정] 팀 dev 변경(도크 앞 자리 S7-2 등)이나 대역이 운반 로봇의 움직임 · 시각을 바꿔 붙어 서기가 생긴 자리와 때를 만들었는지는
  이 자료로 가리지 못한다. 고칠 곳을 고를 때 변경분의 기여는 배제된 것이 아니다. 다만 붙어 선 자리에서 1.5 mm 여유는 어떤 타이밍에서도 같다.

## 원인 2: 3판 summary.json 없음 = 청소 로봇이 집에서 IDLE을 한 번도 보고하지 않은 채 둘째 바퀴로 떠나 시나리오가 끝나지 않음

- [확정] scenario_monitor에는 Traceback이 없다(`data/run3_launch_excerpt.txt`). 순서: 판 도구가 `stop: ships 8, laps 1, no summary.json 140 s after`
  (`run_h4.sh:111-117`, `SUMMARY_WAIT_S=120` `:30`)로 SIGINT를 보냄(launch.log 시각 …354.12) → 각 노드 SIGINT 처리 →
  `[ERROR] [scenario_monitor_node-26]: process has died [pid 1537173, exit code 1, ...]`(launch.log 646행) → `was required: shutting down launched system`.
  exit code 1은 `scenario_monitor_node.py:347` `code = 1 if node.exit_code is None else node.exit_code`: 결과를 쓰기 전에 끊기면 1로 끝난다.
  같은 때 fake_bridge의 `ExternalShutdownException` Traceback(615행)도 SIGINT의 결과다. 그러니 monitor가 죽은 것은 원인이 아니라 끊은 결과다.
- [확정] 끝나지 않은 까닭: 시나리오 끝은 `outcome.py:18-19` `t >= timeout_s(1800, gz_v7.yaml:5) or _complete()`이고, `_complete`는 모든 주문 끝 +
  `_all_parked`(`laps.py:60-72`: 모든 로봇이 IDLE 또는 DOCKED이고 주차 칸 가까이)다. 3판 pode3 마지막 자세는 (1.333, 0.137) IDLE로
  칸 밖이다(552.7 s). 둘째 바퀴 줄 12 · 13을 `P-3 is held by pode2`로 434.6 s부터 끝까지 미루며 기다렸다(pode2는 334.9 s에 P-3 주차).
- [확정] 1 · 2판과의 차이(`data/lap_done_states.txt`, 관제가 받은 robot_state, 약 0.2 s 간격): 세 판 모두 bay_in(RetreatCmd) 성공 순간
  `CLEAN_LAP_DONE` → 같은 순간 `CLEAN_LAP_START lap 2` + `clean_start` MoveCmd가 나간다(`cleaning.py:1511`, `:1523-1537`).
  1판은 385.4 s, 2판은 372.5 s에 P-1에서 `IDLE` 표본이 하나 있고 summary.json이 곧 쓰였다. 3판은 349.5 s MOVING → 349.62 s 바퀴 끝 →
  349.7 s MOVING으로 IDLE 표본이 없다. 그때 pode1(0.355, 0.107) · pode2(0.61, 0.11)는 IDLE로 칸에 있었다.
- [추측] scenario_monitor도 같은 robot_state를 받으므로 3판에서는 pode3이 칸에서 IDLE인 순간을 보지 못했다. 즉 끝 판정이 청소 로봇의
  한 표본짜리 IDLE에 기대는 경합이다(monitor 쪽 수신 기록은 결과 파일과 함께 쓰이는데 3판은 쓰이지 않아 직접 확인 못 함).
- 누구 코드인가: [확정] IDLE 요구는 개인 main에도 있었다(`laps.py` 차이는 DOCKED 허용 · 칸 입구 제외를 더한 것뿐, 팀 dev 동기화).
  바로 다음 바퀴로 떠나는 것은 개인 청소 로봇 코드(cleaning.py, 이번 병합에서 바뀌지 않은 부분)다. 판 도구는 140 s 뒤 끊는다.
- [확정, Codex 지적 뒤 확인] 둘째 바퀴 출발 뒤 351.1 s에 pode3 IDLE 표본이 하나 더 있다(관제 기록 (0.129, 0.244), E-1 줄 시작점).
  끝 판정은 참 자세를 먼저 쓴다(`zone_checks.py:19-23`). bag 참 자세는 350.93 ~ 351.11 s에 (0.1474, 0.2518)로 멈춰 있고, P-1까지 0.151 m,
  E-1까지 0.030 m다. 팀 동기화가 더한 칸 입구 제외(`laps.py:70`, 0.05 m)로 걸리지만, 개인 main 규칙(P-1 0.15 m 안)으로도 1 mm 차이로
  주차가 아니다. 그래서 이 표본에서는 팀 변경이 결과를 바꾸지 않았다. 다만 1 mm 차이라 monitor가 받은 상태와 참 자세 짝이 조금만 달랐으면
  옛 규칙으로는 끝났을 수 있다(monitor 수신 기록 없음, [추측]). 다시 재는 스크립트 `truth_bay_door.py`, 결과 `data/truth_bay_door.out`.
- [추측] 원인은 시험 도구(끝 판정 · 판 도구)와 청소 로봇이 곧바로 다음 바퀴로 가는 동작의 경합이다. 팀 동기화의 칸 입구 제외는
  351.1 s 표본에서 결과를 바꾸지 않았으나 1 mm 차이여서 기여를 완전히 배제하지는 못한다. 대역 1284ed4ed는 이 경로에 없다(bay_in은 RetreatCmd).
- 3판 기능 항목: [확정] `data/run3_judge_one.jsonl` 단독 판정은 `pass`(주문 8/8, CLEAN_STUCK 0, 벽 · 진열대 0.024, 판 전체 접촉 0, IDLE · pode_fsm 죽음 0,
  만남 없음). 도크 판정만 events.csv가 없어 못 했다(`data/run3_dock.txt` "no single events.csv"). [추측] fleet_record로 세면 DOCKED WORK 8 · OUTBOUND 8,
  DOCK_FAILED · DOCK_REAPPROACH · ROBOT_ISOLATED 0이라 D2 · D3은 맞았을 것이다(D1과 goal 재시도는 세지 않음, 도크 판정기를 돌린 값이 아님).
  G4 접촉 기록(safety.json)도 없어 null이다(기록 항목이라 판정에는 안 들어감).

## 원인 분류

| 실패 | 원인 쪽 | 근거 |
|---|---|---|
| 2판 틈 0.0 | 개인 청소 로봇 붙어 서기 여유(1.5 mm) + 위치 오차 | [확정] 겹침 2.0 mm 재계산, tuck 코드 변경 없음 · [추측] 여유가 회전을 덮지 못함 |
| 3판 판정 못 함 | 시험 도구 끝 판정과 청소 바퀴 재시작의 경합 | [확정] IDLE 표본 없음, exit 1은 SIGINT 경로 · [추측] monitor도 못 봄 |

팀 dev 코드와 대역 1284ed4ed가 직접 원인이라는 근거는 찾지 못했다. 다만 둘 다 기여를 배제하지도 못했다:
2판은 붙어 서기가 생긴 시각과 자리를 만든 운반 로봇 움직임, 3판은 칸 입구 제외가 1 mm 차이로 결과를 바꾸지 않은 점(위 [확정] 항목).

## 확인하지 않은 것

- Gazebo 물리에서 진열대와 실제 접촉했는지(contact · 진열대 자세). 판정은 발자국 다각형 기준이다.
- 개인 main(a3b81e005)만으로 돈 H4 판에서도 붙어 서기 자리 (1.341, 0.278)가 나와 같은 겹침이 생기는지. 붙어 서기 계획(`tuck.plan`)의 `clear` 원 반지름이 회전을 덮는지.
- scenario_monitor가 3판에서 실제로 받은 pode3 상태 순서(결과 파일이 없음). 청소 로봇이 둘째 바퀴를 바로 시작하는 것이 의도인지.
- 3판 도크 판정기 D1 · goal 재시도 항목.

## 파일

- `recompute_gaps.py`: 판정기 함수(`analyze_gz.truth · body · poly_gap · gaps`)로 판마다 · 로봇마다 모든 표본의 벽 · 진열대 틈과 겹친 표본 · 깊이를 낸다.
  WSL에서 `w6_env.sh` + 빌드 `local_setup.bash`를 source하고 `python3 recompute_gaps.py 1_on 2_on 3_on`. 결과 `data/recompute_gaps.out`.
- `robot_window.py`: fleet_record에서 로봇 하나의 상태 · 명령 · 사건을 시각 구간으로 뽑는다(`data/run2_pode3_239_270.txt`, `data/lap_done_states.txt`).
- `data/`: `g4_verdict.json`, `g4_queue.log`, `run_h4.log`, `h4_judge.jsonl`, 판마다 `run<N>_meta.txt` · `run<N>_judge_one.jsonl`,
  `run2_dock.txt` · `run3_dock.txt`, `run3_launch_excerpt.txt`(launch.log 600 ~ 660행), `line_checks.txt`(빌드 트리에서 인용한 줄 번호 확인).
