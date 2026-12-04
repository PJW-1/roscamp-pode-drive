# 청소 로봇 정적 장애물 앞 행동: 설계 메모 (Jira TT-75, 2026-12-03)

청소 로봇이 줄이나 가장자리를 돌다 지도에 없는 물체(상자, 선 사람)를 만났을 때의 행동을 정한다.

> 12-05 v2: 관제 행동(3.1 · 3.2절의 미룸과 다시 시도)을 바꾸는 새 플래그 `clean_obstacle_skip_rest`(기본 끔)는 `docs/design_cleaner_static_v2_2026-12-05.md`에 있다.
이 문서는 1단계 결과다. 코드와 시험은 아직 쓰지 않았다. 판정 기준은 `docs/cleaner_static_obstacle_criteria_2026-12-03.md`에 따로 둔다.

바탕은 main `ae89155d`다. 줄 번호는 모두 이 커밋 기준이다. 다른 브랜치의 줄은 브랜치 이름을 같이 적는다.

검토 반영(12-03 밤, 판을 돌리기 전): Codex 검토의 다섯 지적을 반영했다. 띠 끝(A-1, 2.1 · 2.2 · 2.3절), 벽 추종 중 거짓 정지(A-2, 2.4절), 끼임 판정 창 동안 Nav2 성공과의 경쟁(A-3, 3.3절), 느린 헛돎(A-4, 3.3절), 가장자리 상자 판 필수(A-5, 8절 6번과 기준 문서)다. 8절의 "밤 진행 가정"으로 2단계를 진행한다.

## 0. 사용자 결정과 이 설계의 범위

- 고정 경로 controller의 충돌 검사(`use_collision_detection`)를 켜는 방법은 쓰지 않는다. 벽을 1~3 cm로 따라가는 다리와 부딪히고, 참고 판 d1 · d2 · c1에서 문제가 났다(1.3절).
- 감지는 LiDAR만으로 한다. 앞 띠 안에서 "지도에 없는 점"을 장애물로 본다.
- 새 동작은 모두 기본 끔이다. 끈 상태에서는 main과 같아야 한다.
- 범위: 고정 경로 다리(줄, 가장자리, 나가기, 돌아오기, 붙어 서기)다. Nav2 goal 다리(우회, `BACK_NAV`)와 후진(Retreat)은 이번 범위 밖이다(6절).

## 1. 지금 코드가 하는 일

### 1.1 관제: 줄과 가장자리를 도는 흐름

- [확정] 한 걸음은 `_clean_step`이다(`pc/fleet_core/fleet_core/traffic/zone/cleaning.py:283-315`). goal이 없으면 `_clean_next`가 단계(OUT → LINES → EDGE → BACK → BAY_IN)에 맞는 다음 다리를 만든다(`:376-399`).
- [확정] 줄은 `_clean_line`이 `job.queue` 앞에서 하나씩 꺼낸다(`:401-436`). 다리는 지금 자리에서 청소 격자 위로 줄 시작점까지 가는 길과 줄을 이은 꺾은선이다(`_line_leg`, `:579-591`, 길 찾기 `CleanPlan.way`, `:155-162`). 관제는 상자를 모른다. 그래서 길 찾기도 상자를 피하지 않는다.
- [확정] 운반 로봇과 겹치면 그 줄 앞에서 `clean_wait_max_s`(20 s)까지 기다린다(`_clean_wait`, `:444-452`, `CLEAN_LINE_WAIT`). 그래도 겹치면 미룬다.
- [확정] 미루기는 `_clean_defer`다(`:1359-1369`). `clean_defer_limit`(3)번까지는 `job.waiting`에 넣고 `CLEAN_LINE_DEFERRED`를 낸다. 넘으면 이번 바퀴에서 포기하고(`job.skipped`) `CLEAN_LINE_SKIPPED`를 낸다.
- [확정] 큐가 비면 미룬 줄을 `clean_retry_s`(5 s) 뒤에 다시 큐에 넣는다(`:416-418`). 포기한 줄이 남으면 집에 가지 않고 그 줄부터 다음 바퀴를 시작한다(`_clean_carry_lap`, `:454-473`). 그래서 "바퀴 끝에 다시 시도"는 이미 있다.
- [확정] 가장자리 한 바퀴는 `clean_edge_every`(기본 0, 끔, `pc/fleet_core/fleet_core/common/params.py:148`)일 때 줄 뒤에 돈다(`_edge_due`, `cleaning.py:480-483`). 다리마다 같은 겹침 · 기다림 · 미루기를 쓴다(`_clean_edge`, `:485-514`, `_edge_defer`, `:528-538`). 미룬 가장자리 다리도 `CLEAN_LINE_DEFERRED` · `CLEAN_LINE_SKIPPED` 이름을 쓴다(`:534`, `:538`).
- [확정] 가장자리 선 위에서 다리가 끊기면 지나온 선을 따라 후진으로 물러난다(`_clean_edge_off`, `:540-567`). 물러날 길이 쓸기 검사를 못 지나면 `CLEAN_STUCK`을 내고 `clean_retry_s`마다 다시 본다(`:558-563`).
- [확정] 고정 경로 다리는 `MoveCmd(..., FOLLOW_PATH)`로 보낸다(`_clean_send`, `:1390-1397`). 우회 · `BACK_NAV`는 `NAV_GOAL`(`:1384-1389`), 집 자리 후진 · 가장자리 물러나기 · 비키기 후진은 `RETREAT`다(`:1375-1383`).
- [확정] 다리 성공은 `_clean_result`가 보고 자세로 판정한다(끝점에서 `arrival_tolerance_m` 안, `:1408-1426`). 그 뒤 `_clean_leg_done`이 줄 · 가장자리 다리를 끝낸 것으로 센다(`:1461-1474`).

### 1.2 관제: 로봇이 BLOCKED를 보고했을 때

- [확정] 청소 로봇이 BLOCKED를 보고하면 `BLOCKED_WAIT`를 내고 `clean_blocked_s`(2 s, `params.py:123`)를 센다(`_clean_report`, `cleaning.py:1565-1579`). 그동안 진행점이 `PROGRESS_M`(0.02 m) 넘게 나아가면 다시 센다(`:1574-1577`).
- [확정] 2 s가 지나면 goal을 거둔다(`:1580`). 줄이면 우회를 시도한다(`_clean_detour`, `:1632-1658`). 보고된 장애물 점 둘레 `near_m` 안에 운반 로봇이 있으면 우회 없이 미룬다(`:1648-1652`). 우회는 Nav2 goal로 줄 앞쪽 복귀점까지 가고, 못 쓴 칸은 다음 바퀴의 빈틈(`CLEAN_GAP`)이 된다. 우회 띠가 막히거나 복귀점이 없으면 미룬다(`:1672-1705`).
- [확정] 가장자리 다리면 우회하지 않고 미룬 뒤 물러난다(`:1588-1591`). 물러나는 다리가 막히면 `CLEAN_STUCK`이다(`:1592-1598`).
- 정리: **관제 쪽 미루기 흐름은 이미 있다.** 빠진 것은 로봇이 "앞에 물체가 있어 섰다"를 알리는 일이다.

### 1.3 로봇: pode_fsm과 FollowWall

- [확정] `pode_fsm`은 관제의 경로를 `_send_rest`에서 `SendPath`로 바꾸고(`pode/pode_fsm/pode_fsm/core.py:370-383`), `node.py`의 `_run`이 `FollowPathRunner.send`로 보낸다(`pode/pode_fsm/pode_fsm/node.py:478-482`). controller는 `follow_ros.py:51-59`에서 고른다.
- [확정] 청소 로봇은 앞 경로를 모두 FollowWall로 보낸다. 시뮬은 `cleaner_follow_wall:=true`일 때 `controller_id=FollowWall`, through 비움이다(`sim/fleet_gz_sim/fleet_gz_sim/launch_parts.py:328-341`). 실물은 `CLEANER=1`이면 `follow_wall:=true`다(`tools/real_pode/start.sh:98-103`, `:143`, `tools/real_pode/real_pode.launch.py:46`).
- [확정] 막힘 감시는 local costmap으로 한다(`node.py:180-182`, `:463-473`). 감시는 로봇이 1 s 서 있거나(odom 속도 0.02 m/s · 0.1 rad/s 밑), FollowPath가 중단돼 기다리는 중이거나, 이미 막힘일 때만 돈다(`pode/pode_fsm/pode_fsm/obstacle_watch.py:20-39`, 문턱 `params.py:18-20`). 처음 서면 BLOCKED 전에 자가 복구(후진)를 먼저 한다(`obstacle_watch.py:44-45`).
- [확정] BLOCKED 때 보고하는 장애물 점은 costmap에서 앞 0.30 m, 반폭 0.12 m 띠 안의 가장 가까운 칸이다(`node.py:406-420`, `:632-635`, `obstacle_report.py:33-47`).
- [확정] 그래서 controller가 물체 앞에서 서지 않으면 BLOCKED도 없다. 12-03 R2(FollowWall 브랜치 보고서 11.8.8 끝)가 그 꼴이다. 충돌 검사가 꺼져 있었고, odom이 명령대로 움직여 "서 있음"이 되지 않았다(같은 보고서 11.8.9).
- [확정] FollowWall은 이미 scan과 1 cm 지도(`map_fine`)를 받는다(`pode/pode_follow_wall/src/follow_wall.cpp:119-124`). controller 주기(20 Hz, `pode/pode_nav_config/params/nav2_params.yaml:78`)마다 scan 점을 몸 기준 점으로 바꾸고(`follow_wall.cpp:234-255`), 추정 자세를 경로 틀로 바꾼다(`:195-207`). 마지막에 품은 RPP의 명령을 그대로 돌려준다(`:289-314`).
- [확정] `pode_fsm`도 지도를 받는다. 주문 검사용 `OrderMaps`가 `map` 토픽을 latched로 구독한다(`node.py:134-135`, `order_ros.py:53-61`). scan은 받지 않는다.
- [확정] `pode_scan_filter`는 지도 벽에서 `wall_band_m`(0.05 m) 안의 scan 점을 지우는 노드다(`pode/pode_scan_filter/pode_scan_filter/node.py:40-42`, `wall_band.py:22-33`). 지도를 받을 때 벽 근처 칸 표를 한 번 만들고 점마다 한 칸만 본다. 좁은 띠(`narrow_strips`)가 있을 때만 뜬다(`pode/pode_nav_config/launch/nav2.launch.py:151`, `:254-258`). 시뮬은 기본으로 띄운다(`sim/fleet_gz_sim/launch/gz.launch.py:61-64`). 실물 launch는 `narrow_strips`를 주지 않는다(`tools/real_pode/` 안에 그 이름이 없음, grep).

### 1.4 참고 판에서 본 것 (FollowWall 브랜치 보고서)

`git show origin/feat/cleaner-follow-wall-c2c4-2026-12-02:docs/report_2026-11-30_cleaner_follow_wall.md`

- [확정] R2(11.8.8 끝): 사람 원기둥 앞에서 멈춤 · 미룸 사건이 없었다. 287.5 s부터 판 끝까지 참 자세는 (1.38, 0.083)에 서 있었다. 그동안 odom은 명령대로 움직였고 AMCL도 odom을 따라갔다. 마지막 AMCL 갱신은 참 자세와 약 1.2 m 어긋났다. 관제는 edge 1 · edge 2를 마쳤다고 기록했고, 그 뒤 edge 3에서 `CLEAN_STUCK`을 111번 되풀이했다.
- [확정] d1(11.8.13): 청소 로봇에만 충돌 검사를 켜면 원기둥 앞 56.9 mm에서 섰고, BLOCKED → `CLEAN_LINE_DEFERRED edge 1`로 이어졌다. 그 뒤 `CLEAN_STUCK cannot back off the edge: the way back does not pass the sweep`이 120번 되풀이됐다.
- [확정] d2 · c1(11.8.13): 가장자리가 아닌 양보 이동에서 운반 로봇을 충돌 검사로 보고 네 번 섰고, `NAV_ABORTED after 3 attempts` → `ROBOT_ISOLATED`가 됐다.
- [확정] d3 · d4(장애물 없음): 가장자리 다리 헛멈춤은 0번이었다. 두 판뿐이다.
- [확정] d1의 물러나기 거절을 main 코드로 다시 재 봤다. d1의 참 정지 자세 (1.314, 0.082)와 그 둘레 네 자리에서 `CleanPlan.edge_clear([here, *trail[i::-1]])`은 모두 참이었다(4.4절 명령). [추측] 그래서 d1의 거절은 그 판의 보고 자세(AMCL)나 FollowWall 브랜치의 가장자리 코드(`EDGE_END` 등, main에 없음) 때문으로 본다. 2단계에서 d1 `fleet_record`의 보고 자세로 다시 잰다.

## 2. 감지: 앞 띠 안의 지도에 없는 점

### 2.1 정의

- scan 점을 추정 자세로 지도 틀에 놓는다. 그 점에서 `tau` 안에 지도의 막힌 칸이 있으면 "지도에 있는 점"이다. 없으면 "지도에 없는 점"이다. 벽 추종 중에는 놓기 전에 추정 자세를 벽 오차만큼 옆으로 고친다(2.4절).
- 앞 띠는 남은 경로를 따라 잰다. 몸 앞면에서 경로를 따라 `look` 안이고, 경로 중심선에서 `half` 안인 영역이다. 몸 기준 직선 띠가 아니라 경로 띠로 하면, 꺾이는 곳을 자연히 뺀다.
- 띠는 경로 끝에서 자르지 않는다. 마지막 구간을 그 방향으로 `front + end_margin`(0.04 + 0.03 = 0.07 m)만큼 늘인 선까지 본다(2.3절 끝 "띠 끝").
- 띠 안의 지도에 없는 점을 경로를 따라 가까운 순으로 본다. 그 점에서 `cluster`(0.10 m) 안에 든 점이 `n_min`개 이상인 첫 점이 그 scan의 장애물 점이다(3단계 검토 반영: 앞의 고립 잡음 점 하나가 뒤 상자를 가리지 않게). 장애물 점이 앞 scan의 장애물 점에서 `same_m`(0.10 m) 안인 scan이 `k`번 이어지면 "장애물 있음"이다. 장애물 점이 없는 scan이 `k`번 이어지면 "없음"이다.
- 장애물 거리 `d`는 몸 앞면에서 장애물 점까지 경로를 따라 잰 길이다(늘인 선 위면 그 길이를 더한다). scan 사이에는 odom 이동만큼 줄인다.
- "있음"인 동안 다른 자리(지금 장애물 점에서 `same_m` 밖)의 장애물 점은 `k`번 이어지기 전까지 지금보다 가까울 때만 쓴다. 가까운 물체 앞에 선 뒤 먼 덩어리가 한 번 잡혀도 거리 · 속도 제한이 풀리지 않게 하려는 것이다(3단계 검토 반영).

### 2.2 제안 값과 근거

| 이름 | 제안 | 근거 |
|---|---|---|
| 지도 | `map_fine`(1 cm) | AMCL · FollowWall · 스캔 거르개가 쓰는 지도와 같다(`cleaner_follow_wall.yaml`의 `map_topic`, `nav2_params.yaml:43`). 실물 costmap 지도 `arena_v7_a`는 2.5 cm(`tools/real_pode/maps/arena_v7_a.yaml:6`), 시뮬 costmap 지도는 5 cm(`sim/fleet_gz_sim/maps/arena_v7.yaml`)라 벽 위치가 칸 반만큼 흐리다. 청소 격자도 2.5 cm다(`pc/fleet_core/fleet_core/coverage.py:19`) |
| `tau` 지도 여유 | 0.05 m | AMCL 오차 2~3.5 cm(사용자 지시, 11.8.12의 A 몫 −8 ~ −19 mm와 맞음)에 1.5 cm를 더했다. 라이다 거리 잡음은 모델 기본 σ 0.02 m지만(`sim/fleet_gz_sim/urdf/pode_sim.urdf.xacro:13`, `:101`), 청소 로봇이 있는 시뮬 판은 σ 0.003 m가 기본이다(`gz.launch.py:105`, `:113` `lidar_noise`). 실물(서 있는 pode2)에서 잰 값은 0.001~0.002 m다(같은 줄 설명). 벽을 비스듬히 스치는 빔은 잡음이 주로 벽을 따라 생긴다. 정면 벽은 경로 띠가 경로 끝에서 끝나 거의 들지 않는다. `wall_band_m` 0.05(D2 측정으로 고른 값, `gz.launch.py:63-64`)와도 같다 |
| `half` 띠 반폭 | 0.076 m | 몸 반폭 0.056 m(`coverage.py:37-40` 발자국)에 옆 여유 0.02 m. 벽 추종 틈 1~3 cm에서 벽은 중심선에서 0.066~0.086 m라 띠에 든다. 그래서 지도 차분이 꼭 필요하다. 벽은 지도에 있어 빠진다 |
| `look` 앞 거리 | 몸 앞면에서 0.30 m. 경로 끝 너머로는 `front + end_margin`까지만 | 0.12 m/s(`coverage.py:29`)에서 감속 구간(0.20 m에서 시작)과 감지 지연 2.4 cm를 담고 여유를 둔다 |
| `front` 몸 앞면 | 0.04 m | 발자국의 가장 앞 x가 0.040 m다(`coverage.py:38` `FOOTPRINT`) |
| `end_margin` 끝 여유 | 0.03 m | 경로 끝에 선 몸 앞면(끝 + 0.04 m) 바로 앞의 물체를 띠에 넣는다. 추정 자세가 실제보다 3.5 cm 뒤인 경우를 담는다 |
| `cluster` 덩어리 | 0.10 m | 0.08 m 상자 면은 한 덩어리에 든다. 벽 추종 중 흩어진 잡음 점은 한 덩어리에 5개가 모이기 어렵다(2.4절) |
| `same_m` 같은 자리 | 0.10 m | 정지 물체는 지도 틀에서 scan마다 거의 같은 자리에 있다. 0.12 m/s에서 scan 사이 1.2 cm 움직인다. 잡음 점은 scan마다 자리가 바뀐다 |
| 감속 `a_slow` | 0.05 m/s² | 허용 속도 √(2 · a_slow · (d − d_stop))가 0.12 m/s가 되는 거리는 d = 0.204 m다. 그래서 감속은 약 0.20 m에서 시작하고, 0.12 m/s에서 2.4 s 걸려 `d_stop`에 선다. 비례식(속도 ∝ 남은 거리)은 끝없이 기어 가 서지 않아서 쓰지 않는다 |
| 정지 `d_stop` | 0.06 m | 반응 지연(scan 0.1 s + 주기 0.05 s + 이어짐 `k`) 약 0.2 s 동안 0.024 m를 더 간다. Gazebo 바퀴 감속 2.0 m/s²(`pode_sim.urdf.xacro:27`)로 멈추는 길이는 0.004 m다. 그래도 몸 앞면 틈이 약 3 cm 남는다. 그 자리에서 제자리로 돌 수 있다: 회전 중심 앞 꼭짓점 반경은 0.063 m로 앞면(0.040 m)보다 0.023 m 크다 |
| `n_min` 점 수 | 5 | 0.08 m 상자 면은 0.30 m에서 약 0.27 rad다. 시뮬 라이다 640점/바퀴(0.0098 rad, `pode_sim.urdf.xacro:82`)로 약 27점, 0.06 m에서 100점이 넘는다. 잡음 한두 점은 거른다. 지름 2 cm 다리(0.30 m)는 약 7점이라 잡힌다 |
| `k` 이어짐 | scan 2번(10 Hz에서 0.2 s) | 한 번 튄 점을 거른다. 반응 지연을 0.1 s 늘린다 |

- [추측] 실물 라이다의 점 수와 잡음은 재지 않았다. 실물에서 `n_min`을 바꿔야 할 수 있다.
- 감속 · 정지: 품은 RPP의 명령 (v, w)를 먼저 받는다(RPP의 경로 상태를 그대로 두려는 것이다). 허용 속도가 |v|보다 작으면 v와 w를 같은 비율(허용 속도 / |v|)로 줄인다. 같은 비율이라 곡률은 그대로다. `d ≤ d_stop`이면 (0, 0)이다. 물체가 사라지면("없음" `k`번) 바로 이어 간다. 관제나 `pode_fsm`이 다시 보내지 않아도 된다.

### 2.3 감지하지 않는 것과 대가

- 다른 로봇은 지도에 없으므로 장애물로 잡힌다. 몸 앞에 운반 로봇이 들어오면 청소 로봇은 선다(안전 쪽). 관제는 지금처럼 보고 점 둘레의 운반 로봇을 보고 미룬다(`cleaning.py:1648-1652`). d2 · c1의 격리는 goal이 `NAV_ABORTED`로 세 번 끝나서였다. 이 설계는 goal을 끝내지 않고 세워 두므로 같은 길로 가지 않는다고 본다([추측]). 기준 문서에 운반 로봇과 함께 도는 판을 넣었다.
- 벽에서 `tau`(0.05 m) 안에 붙은 얇은 물체는 못 본다. 가장자리 다리 위 상자는 경로 쪽 면이 벽에서 0.05 m를 넘어 잡힌다(0.08 m 상자를 가장자리 선 0.086 m에 놓으면 면이 벽에서 0.046~0.126 m).
- 경로 띠 밖에서 몸 옆으로 다가오는 것은 보지 않는다. 제자리 회전 때 뒤 꼭짓점이 쓸고 가는 곳도 보지 않는다.
- 띠 끝(검토 A-1 반영): 앞 판은 띠를 남은 경로 끝에서 잘랐다. [확정] 그러면 몸 앞면(중심 + 0.04 m)이 경로 끝을 지나는 마지막 0.04 m 안의 물체는 띠 밖이다. 추정 자세가 실제보다 뒤면 그 폭이 늘어, 상자 점은 띠 밖인데 몸이 닿을 수 있다. 그래서 띠를 경로 끝 너머 0.07 m까지 늘인다. 줄 끝 벽은 문제가 되지 않는다. [확정] 줄 끝점은 청소 격자 빈칸이라 벽 · 진열대에서 `solid_reach` 0.113 m 이상 떨어져 있다(`coverage.py:147`, `:170`). 늘인 띠 끝은 벽 면에서 0.043 m 앞이다. 추정 자세가 3.5 cm 앞으로 어긋나도 벽 점은 띠 끝에서 0.008 m 밖이다. 띠 안에 든다 해도 벽은 지도에 있어 지도 차분이 뺀다(벽 점과 지도 벽 거리는 자세 오차 3.5 cm 안팎으로 `tau` 0.05 m 안).

### 2.4 벽 추종 중 거짓 정지 (검토 A-2 반영)

- 위험 [추측]: 벽 추종 틈 1 cm면 벽은 경로 중심선에서 0.066 m라 띠(반폭 0.076 m) 안이다. 추정 자세가 벽 쪽으로 3.5 cm 어긋나고 거리 잡음이 같은 쪽으로 1.5 cm를 넘으면(모델 기본 σ 0.02 m라면 흔하다), 그 벽 점은 지도 벽에서 `tau` 0.05 m 넘게 떨어져 "지도에 없는 점"이 된다. 띠 안 벽 점은 약 80개라(0.34 m, 빔 간격 0.0098 rad) 한 scan에 몇 개에서 열몇 개가 나올 수 있다. 그러면 벽 앞에서 거짓으로 선다.
- 막는 장치 1, 벽 오차 고침: FollowWall은 주기마다 옆 벽을 직선으로 맞춰 잰 거리와 지도 기대 거리의 차 e를 이미 낸다(`follow_wall.cpp:257-272`, `measureWall`). 그 판정이 믿을 만하면(`wall_seen`) 지도 차분에 쓰는 자세를 벽 법선 쪽으로 −e만큼 옮긴다. 그러면 남는 옆 어긋남은 맞춤 잔차(`max_fit_rms` 0.008 m 이하) 수준이고, 잡음만으로 5 cm를 넘는 점은 드물다(σ 0.02 m에서도 2.5σ, 청소 판 기본 σ 0.003 m에서는 없다). 벽을 못 맞추면 고치지 않는다.
- 막는 장치 2, 덩어리와 이어짐: 한 점 이상이 아니라 한 점 둘레 0.10 m 안에 `n_min` 5개가 모여야 하고, 그 자리가 scan `k`(2)번 이어져 같아야(0.10 m 안) 한다. 잡음 점은 벽을 따라 흩어지고 scan마다 자리가 바뀐다.
- 남는 위험 [추측]: 벽을 맞추지 못하는 곳(벽 끝, 모서리, 진열대 틈)에서 자세가 크게 어긋나면 거짓 정지가 남을 수 있다. 거짓 정지는 섰다가 "없음"이 이어지면 스스로 이어 가고, 이어지면 관제가 10 s 뒤 그 다리를 미룬다(덮는 칸이 줄 뿐 부딪히지 않는다).
- 확인: 기준 문서의 "상자 없는 판"(G5, 가장자리 한 바퀴 켬)이 이 위험을 재는 판이다. 가장자리 다리 네 개가 벽을 1~3 cm로 따라간다. 감지 0, 막힘 보고 0이어야 한다. [확정] 청소 로봇 시뮬 판의 기본 잡음 σ 0.003 m는 실물 측정 0.001~0.002 m와 가깝다(`gz.launch.py:105`). 그래서 이 위험은 주로 추정 자세 오차에서 온다. 벽 오차 고침이 없으면 자세 오차 5.5 cm에서 거짓 감지가 나고, 있으면 나지 않는 것을 gtest(`FollowWallWatchNoFixTest`, `FollowWallWatchTest.AWallOneCentimetreFromTheBodyWithAPoseErrorIsNotAnObstacle`)로 보였다.

## 3. 행동

### 3.1 줄 다리

1. 감속 · 정지: FollowWall이 2.2절대로 줄이고 선다. goal은 끝내지 않는다.
2. 로봇 보고: `pode_fsm`이 감지 신호를 받으면 자가 복구(후진) 없이 1 s 뒤 BLOCKED를 보고한다. 장애물 점은 감지기가 준 가장 가까운 점이다.
3. 기다림: 관제는 새 값 `clean_obstacle_wait_s`(제안 10 s)를 센다. 그 안에 비키면 FollowWall이 스스로 이어 가고, BLOCKED가 풀려 관제의 셈도 멈춘다(지금 `cleaning.py:1566-1568`과 같다). 10 s는 운반 로봇의 `blocked_mark_s`(Pode 계약 4절 표)와 같고, 지나가는 사람이 비킬 시간으로 잡았다([추측]).
4. 미룸 · 알림: 10 s가 지나면 goal을 거두고 그 줄을 미룬다(`_clean_defer`, 사건 `CLEAN_LINE_DEFERRED`). 같은 때 새 사건 `CLEAN_OBSTACLE`(WARN)을 낸다. 내용: 줄(또는 가장자리 다리) 번호, 장애물 점, 기다린 초, 이번 바퀴의 미룬 횟수.
5. 다음 줄: 장애물 점을 이번 바퀴 동안 기억한다(`job.obstacles`). 로봇이 BLOCKED에 점을 싣지 않았으면 어림한 점(줄 앞 0.5 m)은 기억하지 않고 사건에 "no point reported"로 적는다. 어림한 점이 엉뚱한 줄을 미루게 하는 것을 헤드리스 판에서 보았다(가짜 로봇은 몸 방향 앞만 보아, 돌기 전에 막히면 점을 싣지 않는다). 다음 다리의 길은 `CleanPlan.way(here, to, away=...)`로 그 점에서 `clean_obstacle_reach_m`(제안 0.15 m) 넘게 떨어진 길만 찾는다(`away`는 이미 있다, `cleaning.py:155-162`). 지금 자리가 그 둘레 안이면 출발 칸이 막히지 않게 "지금 거리 − 두 칸(0.05 m)"까지만 비킨다. 그래도 몸 반폭 + 0.02 m(0.076 m)보다 덜 비키지는 않는다(3단계 검토 반영: 전에는 하한이 없어 길이 점에서 0.052 m를 지나 몸 반폭 0.056 m 안에 들었다, `test_zone_clean_static.py`). 줄 자체가 그 둘레를 지나면 보내지 않고 미룬다(같은 사건, 이유 "near obstacle at (x, y)"). 0.15 m는 보고 점이 물체의 가까운 면이라 물체가 그 뒤로 0.12 m까지 있을 수 있어서다(0.08 m 상자의 대각 + 몸 반폭 일부, [추측]).
6. 바퀴 끝 다시 시도: 큐가 비어 미룬 줄을 다시 넣을 때(`:416-418`) 기억한 점을 지운다. 그래서 실제로 가서 다시 본다. 미룬 횟수가 `clean_defer_limit`(3)를 넘으면 지금처럼 포기하고 다음 바퀴 맨 앞으로 넘어간다(`:1363-1367`, `:454-473`).

- 우회와의 관계: 지금 줄 다리의 BLOCKED는 우회부터 한다(1.2절). 이 설계는 켬일 때 우회하지 않고 바로 미룬다. 사용자 지시의 순서(기다림 → 미룸)를 따른 것이고, 0.35 m 통로(가운데 통로, 진열대 사이)에서는 우회 띠가 거의 늘 막히기 때문이다. 넓은 곳에서는 우회가 덮는 칸을 늘릴 수 있다. 우회를 남길지는 사용자 결정이다(8절 1번). 기준 문서는 바로 미루는 쪽으로 적었다.
- 운반 로봇 때문인 막힘(보고 점 둘레 `near_m` 안에 운반 로봇)은 지금 흐름(`clean_blocked_s` 2 s 뒤 미룸)을 그대로 쓴다. `CLEAN_OBSTACLE`도 내지 않는다.

### 3.2 가장자리(FollowWall) 다리

- 1~4는 줄 다리와 같다. 4에서 `_edge_defer`(`cleaning.py:528-538`)로 미루고, 지금처럼 지나온 선을 따라 후진으로 물러난다(`_clean_edge_off`, `:540-567`). 뒤는 방금 지나온 길이라 비어 있다고 본다.
- 가장자리 다리는 우회하지 않는다(지금과 같다, `:1588-1591`). 미룬 다리는 가장자리 큐가 빌 때 다시 시도하고, 한도를 넘으면 그 바퀴에서 포기한다(`CLEAN_EDGE_DONE`의 `skipped`). 가장자리는 다음 바퀴로 넘기지 않는다(지금과 같다, `_edge_reset`).
- d1처럼 물러나기가 쓸기 검사에 걸려 `CLEAN_STUCK`이 되풀이되는 일이 남아 있을 수 있다(1.4절). 2단계에서 d1의 보고 자세로 헤드리스 시험을 먼저 만든다. 재현되면 물러나는 길의 검사를 "지금 자리 → 선 위 가장 가까운 점"(몸만, 넓히지 않음)과 "선 위 점부터 시작점"(지금 검사)으로 나눈다. 재현되지 않으면 고치지 않는다.

### 3.3 끼임: odom만 늘고 스캔은 그대로

> 12-05 고침: G5에서 이 판정의 회전 갈래가 제자리 흔들기를 끼임으로 보았다(`results/2026-12-05/cleaner_stall/README.md`). 새 판정(처음 · 끝 scan 맞춤 투표)은 `docs/design_cleaner_stall_2026-12-05.md`이고 `FollowWall.static_watch.progress_mode: match`로 켠다. 아래는 기본값(`scan_change`)인 12-03 설계 그대로다.

- 지금은 진행을 위치 추정으로만 판정한다(Nav2 성공, `core.py:251-256`, 관제 `cleaning.py:1408-1426`). R2에서 AMCL이 odom을 따라가 1.2 m 어긋났다(1.4절). 그래서 AMCL은 판정 신호로 쓰지 않는다.
- 판정 신호: 같은 시간 창 `W` 동안 (가) odom이 말하는 이동과 (나) scan의 변화량을 견준다.
  - (가) odom 이동: controller가 받는 odom 속도(`computeVelocityCommands`의 `velocity`)를 적분한 |v| 길이와 |w| 각.
  - (나) scan 변화: 창 처음과 끝에서 각각 scan 3개를 빔마다 평균한 거리의 차 |Δr|를, 두 끝 모두 2 m 안인 빔에서 평균한 값.
- 문턱(검토 A-4 반영): 절대 이동 문턱 대신 비율을 쓰고 창을 늘린다. `W` = 3.0 s. 아래 둘 가운데 하나가 맞으면 "의심"이다.
  - 직진: (가) 길이 ≥ `travel_min` 0.06 m이고 (나) < `ratio` 0.3 × (가) 길이.
  - 회전: (가) 각 ≥ 0.5 rad이고 (나) < 0.02 m.
  - [확정] 앞 판의 절대 문턱(2 s에 0.10 m)은 odom 0.04 m/s 헛돎(2 s에 0.08 m)을 놓친다. 비율 문턱은 0.04 m/s면 3 s에 0.12 m라 (나) 문턱 0.036 m가 되어 잡는다. 0.02 m/s(3 s에 0.06 m)까지 잡는다. 감속 중 끼임도 창 안 (가) 길이가 0.06 m를 넘으면 잡는다.
  - 한계 [확정]: 3 s 창에 odom 이동이 0.06 m 밑인 헛돎(평균 약 0.02 m/s 밑)은 잡지 못한다. 문턱은 바꾸지 않았다(낮추면 선 로봇의 scan 잡음과 가까워진다). gtest `ProgressWatch.SlipBelowTheTravelFloorIsNotCaught`(0.015 m/s)가 이 한계를 적어 둔다. 이렇게 느린 헛돎에서도 추정 자세는 odom을 따라 3 s에 0.06 m 밑으로만 가므로, 목표 바로 앞이 아니면 Nav2 성공이 먼저 오기는 어렵다고 본다([추측]).
  - (나)의 근거 [추측]: 잡음이 큰 쪽(모델 기본 σ 0.02 m)으로 잡는다. σ 0.02 m인 빔을 scan 3개로 평균하면 σ 0.0115 m, 두 끝의 차는 σ 0.016 m, |Δr| 평균은 약 0.013 m다. 그래서 선 로봇의 (나)는 약 0.013 m다. 실제로 d만큼 곧게 움직이면 빔마다 |Δr|는 대략 d·|cos φ|라 평균 약 0.64 d다. 0.3 d 문턱은 그 절반 밑이고, d = 0.06 m에서 0.018 m로 선 로봇 값(0.013 m)보다 크다. 청소 판 기본 σ 0.003 m면 선 로봇 값은 약 0.002 m라 여유가 더 크다. 긴 복도처럼 2 m 안의 빔이 모두 옆벽에만 닿는 곳에서는 실제로 움직여도 (나)가 작아 거짓 끼임이 날 수 있다([추측]). v7 경기장(2.28 × 1.28 m)은 앞뒤 벽이 거의 늘 2 m 안이다.
  - 숫자는 [추측]이다. 기준 문서 O1이 기존 bag으로 잰다. R2 bag의 287.5~330 s(참 자세는 섰고 odom은 움직임)가 양성 예, 장애물 없는 b1~b6 · d3 · d4 bag이 음성 예다.
- 두 단계(검토 A-3 반영):
  1. 의심: 조건이 맞는 첫 주기부터 FollowWall은 바로 (0, 0)을 낸다. Nav2 controller_server는 주기마다 목표 도달을 추정 자세(goal checker)로 본다([추측], Nav2 Jazzy 소스를 이 PC에서 다시 보지는 않음). R2처럼 AMCL이 odom을 따라가면 판정 창 동안 추정 자세가 목표에 닿아 Nav2가 먼저 성공을 돌려줄 수 있다(12-03 R2에서 edge 1 · 2를 완료로 셌다, 1.4절). 의심 단계에서 바퀴를 세우면 odom이 멈추고, 그래서 추정 자세도 목표로 더 가지 않는다.
  2. 확정: 의심 조건이 `hold` 1.0 s 이어지면 "진행 없음"이다. 섰으니 (가)는 창에 남은 앞 이동으로 잰다(창 3 s가 hold 1 s보다 길다). 의심이 풀리면(조건이 거짓) 명령을 돌려준다.
- 의심된 다리의 성공: `pode_fsm`은 `static_watch`의 의심(`suspect`) 또는 진행 없음이 참인 동안이나 마지막 참에서 `suspect_grace_s` 1.0 s 안에 FollowPath 성공이 오면, 성공으로 끝내지 않고 `NO_PROGRESS`로 끝낸다. 메시지 지연(2 Hz 재발행, 바뀔 때 바로 냄)을 덮는 여유다. 그래서 관제는 그 다리를 완료로 세지 않는다.
- 결과와 의심의 도착 순서(3단계 검토 반영): FollowWall은 의심을 낸 뒤에 Nav2가 성공을 돌려줘도, 두 메시지는 다른 토픽 · 다른 보조 실행기로 오므로 `pode_fsm`에 성공이 먼저 닿을 수 있다. 그래서 `static_watch_topic`을 주면(`FsmParams.static_watch`) 목표에 닿은 성공을 바로 완료로 보내지 않고 `success_hold_s` 0.3 s 미룬다. 그동안 진행 없음이 오면 바로, 그 뒤에는 결과 시각 앞 `suspect_grace_s` 창부터 지금까지 의심이 있었으면 `NO_PROGRESS`로 끝내고, 없었으면 성공으로 끝낸다. 0.3 s는 FollowWall 주기(20 Hz) 6번이다. 의심은 바뀌는 주기에 바로 내므로 두 토픽의 도착 차(같은 PC 안에서 수 ms~수십 ms, [추측])를 넉넉히 덮는다. 대가는 청소 다리마다 완료가 0.3 s 늦는 것이다. 끄면(토픽 없음) 지금처럼 바로 완료로 보낸다.
- 남는 한계: 판정 창(3 s)이 차서 의심이 서기 전에 추정 자세가 목표에 닿으면, 그 성공은 의심 없이 온 성공이라 막지 못한다. 의심 단계부터 FollowWall이 (0, 0)을 내 odom과 추정 자세가 더 가지 않게 하는 것으로 그 몫을 줄일 뿐이다. 목표에서 3 s 주행 거리(0.12 m/s에서 0.36 m) 안에서 시작된 끼임은 성공으로 셀 수 있다([추측], Gazebo G8b가 보는 몫).
- 행동: "진행 없음"이면 FollowWall은 (0, 0)을 낸다(그 경로 동안 걸어 둔다. 새 경로를 받거나 `reset`이면 푼다). `pode_fsm`은 그 goal을 새 이유 `NO_PROGRESS`로 실패로 끝낸다. 관제는 그 다리를 마친 것으로 세지 않는다. 위치 추정을 믿을 수 없으므로 물러나기 · 다음 다리를 보내지 않는다. 새 사건 `CLEAN_NO_PROGRESS`(ERROR)를 내고 그 자리에 세운다. 운영자가 로봇을 옮기고 위치를 다시 잡는다. 이 처리(자동으로 풀지 않음)는 8절 밤 진행 가정 3번이다.
- 오프라인 재생(기준 O1)은 신호만 본다. 판정 창 동안 Nav2 성공과 의심 멈춤의 경쟁은 볼 수 없다. 그래서 기준 문서에 Gazebo R2 꼴 판(움직이지 않는 원기둥과 벽 사이)을 필수로 넣었다.
- 보조 신호(판정에 쓰지 않음): scan 점 가운데 지도에서 `tau` 안인 점의 비율. 위치 추정이 크게 어긋나면 떨어진다. FollowWallState에 같이 실어 bag으로 보기만 한다.

## 4. 나누기와 계약

### 4.1 로봇 쪽

- 감지 · 감속 · 끼임 판정은 FollowWall 안에 둔다(`pode/pode_follow_wall`). 까닭:
  - scan · `map_fine` · 경로 · 추정 자세 · odom 속도를 이미 다 받는다(1.3절). 새 구독이 없다.
  - 명령을 바로 줄일 수 있어 반응이 빠르다(controller 주기 안).
  - 청소 로봇의 고정 경로 다리는 모두 FollowWall을 지난다(1.3절). 운반 로봇은 건드리지 않는다.
- 새 출력: 토픽 `<controller 이름>/static_watch`(새 메시지 `pode_follow_wall/msg/StaticWatch.msg`). 칸: `header`, `bool obstacle`, `geometry_msgs/Point point`(지도 틀), `float64 distance`, `int32 points`, `float64 speed_cap`, `bool suspect`, `bool no_progress`, `float64 odom_travel`, `float64 odom_turn`, `float64 scan_change`, `bool wall_fixed`. `obstacle` · `suspect` · `no_progress`가 바뀔 때 바로 내고, 셋 가운데 하나가 참인 동안 2 Hz로 다시 낸다.
- `pode_fsm`(`pode/pode_fsm`):
  - `FrequentInputs`(`node.py:683-703`)에 위 토픽 구독을 더한다. 주 노드의 wait set에 실체를 더하지 않는다.
  - `_obstacle`(`node.py:463-473`)은 감지기가 "있음"이면 costmap과 상관없이 참을 준다. 시뮬에서 벽 옆 좁은 띠의 상자는 스캔 거르개가 costmap에서 지울 수 있기 때문이다(`scan_filter.yaml`).
  - 감지기가 "있음"인 동안 서면 자가 복구를 하지 않고 바로 막힘으로 둔다(`obstacle_watch.py:44-48`의 분기).
  - BLOCKED 보고의 장애물 점은 감지기 점을 먼저 쓴다(`node.py:632-635`). `obstacle_kind`는 지금처럼 `unknown`이다.
  - `no_progress`면 지금 Move를 `NO_PROGRESS`로 끝내고 FollowPath를 거둔다(`core.py:386-405`의 `_end_active`).
  - FollowPath 성공이 와도 `suspect` · `no_progress`가 참이거나 마지막 참에서 `suspect_grace_s`(1.0 s) 안이면 `NO_PROGRESS`로 끝낸다. 감지기를 받으면 성공을 `success_hold_s`(0.3 s) 미뤄 결과보다 늦게 온 의심도 본다(3.3절).
  - Nav2 진행 검사(0.05 m / 10 s, `nav2_params.yaml:93-96`)가 10 s 뒤 FollowPath를 중단해도, 감지기 "있음"이면 지금 규칙대로 기다림이 된다(`core.py:261-268`). 물체가 1 s 안 보이면 다시 보낸다(`obstacle_watch.py:52-65`).

### 4.2 관제 쪽 (`pc/fleet_core`)

- `cleaning.py`: 3.1 · 3.2 · 3.3의 기다림 · 바로 미룸 · 장애물 점 기억 · `CLEAN_OBSTACLE` · `CLEAN_NO_PROGRESS`.
- 진행 없음 뒤 푸는 길: 새 명령을 만들지 않는다. 운영자가 로봇을 옮긴 뒤 기존 `confirm_clear`(OUT_OF_SERVICE, `traffic/zone/health.py:66-107`)와 `reinstate`(`:110-132`, 새 `CleanJob`을 만든다)를 쓴다. 그 전까지 관제는 그 청소 로봇에 다리를 보내지 않는다.
- `common/params.py`와 `data/fleet_params.yaml`: 새 값 셋.

### 4.3 메시지 · 사건 계약

- `fleet_interfaces`는 바꾸지 않는다. [확정] `RobotState`에 `obstacle_x` · `obstacle_y` · `obstacle_kind`가 이미 있다(`interfaces/fleet_interfaces/msg/RobotState.msg`). `FleetEvent`의 `code`는 문자열이라 새 사건 이름에 메시지 변경이 필요 없다.
- `docs/Pode_계약.md`는 이번에 고치지 않는다(8절 밤 진행 가정 4번). 바꿀 안: 4절 "follow_path의 BLOCKED"에 감지기를 원천으로 더하고, 실패 이유 `NO_PROGRESS`(진행 없음, 끼임 의심 중 성공 포함)를 더한다. 사용자가 확인하면 따로 고친다.
- 새 사건(제안):

| 이름 | 등급 | 낼 때 | 내용 |
|---|---|---|---|
| `CLEAN_OBSTACLE` | WARN | 장애물 때문에 줄 · 가장자리 다리를 미룰 때, 또는 기억한 장애물 둘레라 보내지 않고 미룰 때 | `line 6: obstacle at (1.37, 0.64) for 10 s, deferred (1)` 꼴 |
| `CLEAN_NO_PROGRESS` | ERROR | 로봇이 `NO_PROGRESS`로 다리를 끝냈을 때 | 다리, 보고 자세, `stands still until the operator moves it` |

- 미루기 · 포기는 기존 `CLEAN_LINE_DEFERRED` · `CLEAN_LINE_SKIPPED`를 그대로 낸다. 분석 도구(`tools/cleaner_defer_sweep.py`, `analyze.py`)가 이미 읽는 이름이다.

### 4.4 이 문서에서 돌린 계산 (코드 변경 없음)

- 줄과 가장자리 다리 좌표: `coverage.make_plan(load_fleet_map("v7"))`. 줄 14개, 가장자리 다리 4개.
- d1 물러나기 재기: `CleanPlan(site).edge_clear([here, *edges[1][i::-1]])`을 here = (1.314, 0.082), (1.314, 0.086), (1.314, 0.090), (1.30, 0.086), (1.25, 0.086)로 냈다. 다섯 모두 `True`였다.
- 상자와 줄의 몸 틈(5.2절): 0.08 m 상자 면과 줄 선분 거리 − 0.056 m.

## 5. Pi 4 CPU 부담

- [확정] FollowWall은 지금도 주기마다 scan 점 전부를 몸 기준으로 바꾼다(`follow_wall.cpp:246-255`).
- 더하는 일: 새 scan이 왔을 때만(10 Hz) 점마다 경로 띠 검사(남은 경로 0.34 m, 경로 점 간격 0.05 m라 선분 약 7개)와 지도 표 한 칸 조회다. 지도 표는 지도를 받을 때 한 번 만든다(`tau` 안에 막힌 칸이 있는지, `pode_scan_filter`의 `near_cells`와 같은 방법). 1 cm 지도는 228 × 128칸이다(`sim/fleet_gz_sim/maps/arena_v7_fine.pgm` 머리, 실물 `tools/real_pode/maps/arena_v7_fine.pgm`도 같음). 반지름 5칸이면 한 번에 약 240만 번 비교다. 끼임 판정은 scan 6개를 들고 빔마다 차를 낸다(빔 640개).
- [추측] 주기당 수천 번의 덧셈 · 비교라 controller_server(C++)에서 1 % 밑이다. `pode_fsm`은 2 Hz 안팎의 작은 메시지 구독 하나를 보조 노드에 더한다. `pode_fsm` 주행 중 CPU(Pi 4 55~57 %, `docs/report_2026-11-27_pode_fsm_drive_cpu.md:4`)를 늘리지 않으려고 scan을 `pode_fsm`에서 받지 않았다.
- 대안 비교:
  - `pode_fsm`에서 scan을 직접 받기: 10 Hz Python 콜백이 이미 무거운 노드에 더해진다. 쓰지 않는다.
  - 따로 노드(`pode_scan_filter` 꼴, Python): 프로세스와 scan 구독이 하나 더 생기고, 명령을 줄이려면 다시 FollowWall에 알려야 한다. 쓰지 않는다.
- 2단계 Gazebo 판에서 controller_server와 `pode_fsm`의 CPU를 켬 · 끔으로 적는다(판정 밖 참고). Pi 4 실측은 실물 판 때 한다.

## 6. 기본 끔 플래그

| 자리 | 이름 | 기본 | 켜면 |
|---|---|---|---|
| FollowWall 파라미터 (`pode/pode_follow_wall/params/cleaner_follow_wall.yaml`) | `FollowWall.static_watch.enabled` | `false` | 감지 · 감속 · 끼임 판정과 `static_watch` 토픽 |
| FollowWall 파라미터 | `FollowWall.static_watch.detect` · `.progress` | `true` · `true` | `enabled`일 때 감지와 끼임 판정을 따로 끈다. Gazebo R2 꼴 판의 "감지 끔" 판(기준 G8b)에만 `detect: false`를 쓴다 |
| `pode_fsm` 파라미터 | `static_watch_topic` | `""` | 비어 있지 않으면 구독하고 4.1절대로 쓴다 |
| `pode_fsm` 파라미터 | `success_hold_s` | 0.3 | `static_watch_topic`이 있을 때만 쓴다. FollowPath 성공을 이만큼 미룬다(3.3절) |
| 시뮬 launch (`sim/fleet_gz_sim/launch/gz.launch.py`) | `cleaner_static_watch` | `false` | 청소 로봇의 위 두 값을 켠다. `cleaner_follow_wall:=true`일 때만 받는다 |
| 실물 (`tools/real_pode/start.sh`) | `STATIC_WATCH` | `0` | `CLEANER=1`일 때만 받는다. 다른 값은 거절한다(`FIXED_LINE_CHECK`와 같은 꼴). `pode_fsm`이 `pode_follow_wall` 메시지를 가져오는데 운반 로봇 배포 묶음(`deploy.sh`)에는 그 패키지가 없다. 그래서 켜면 띄우기 전에 로봇에 메시지가 깔려 있는지 보고, 없으면 거절한다(끝 코드 2, 3단계 검토 반영) |
| 관제 (`pc/fleet_core/fleet_core/common/params.py`, `fleet_params.yaml`) | `clean_static_obstacle` | `false` | 3.1~3.3의 관제 처리. 끄면 지금 코드 그대로 |
| 관제 | `clean_obstacle_wait_s` | 10.0 | 켬일 때만 쓴다 |
| 관제 | `clean_obstacle_reach_m` | 0.15 | 켬일 때만 쓴다 |

- 로봇 쪽과 관제 쪽을 따로 켠다. 로봇만 켜면 감속 · 정지와 BLOCKED 보고만 생기고, 관제는 지금 흐름(2 s 뒤 우회)으로 처리한다.
- 범위 밖: 우회(`DETOUR`, Nav2 goal)와 `BACK_NAV`는 FollowWall을 지나지 않는다. 마당 goal controller(`FollowPathGoal`)는 충돌 검사가 늘 켜져 있다(FollowWall 브랜치 보고서 11.8.9). 후진(`FollowPathReverse`)은 뒤를 본다. 이번에는 바꾸지 않는다.

## 7. 시험 방법

### 7.1 헤드리스로 볼 수 있는 몫

- [확정] 머리 없는 세계는 지도에 없는 원(`Obstacle`)을 넣을 수 있다(`sim/fake_robots/fake_robots/world/injections.py:12-18`, `ZoneWorld(injections=...)`, `world/world.py:50-53`). 가짜 로봇은 FollowPath 경로 앞 0.10 m 안에 몸이 닿을 원이 있으면 서고, 1 s 뒤 BLOCKED를 보고한다(`world/runs.py:24-27`, `:41-55`, `:163-168`). 장애물 점은 반폭 0.12 m 띠 안의 가장 가까운 원 둘레다(`world/obstacle_view.py:17-31`).
- 그래서 관제 몫은 헤드리스로 본다: 기다림 10 s, 바로 미룸, `CLEAN_OBSTACLE`, 장애물 점 기억과 둘러 가는 길, 바퀴 끝 다시 시도, 치운 뒤 끝냄, 가장자리 다리 미룸과 물러나기, 끔일 때 main과 같음.
- 끼임은 가짜 로봇에 새 주입(`Slip`: 그 동안 다리를 `NO_PROGRESS`로 끝냄)을 더해야 본다. 관제의 처리만 보는 것이다. Nav2 성공과 의심 멈춤의 경쟁은 헤드리스로 못 본다(Gazebo 기준 G8).
- `pode_fsm` 몫은 Python 단위 시험으로 본다(감지 신호가 있을 때 자가 복구 없음, 보고 점, `NO_PROGRESS` 끝내기). ROS 없이 `core`를 부르는 기존 시험 꼴(`pode/pode_fsm/test`)을 따른다.
- FollowWall 몫은 gtest로 본다(`pode/pode_follow_wall/test`). 합성 scan으로: 경로 위 상자, 벽 1 cm 추종(추정 자세 5.5 cm 어긋남, 벽 오차 고침 켬 · 끔), 줄 끝 정면 벽, 좁은 통로 양쪽 벽, 감속 비율, 끼임 신호.

### 7.2 헤드리스로 못 보는 몫

- 실제 라이다 점(빔 밀도, 잡음, 가려짐)과 지도 차분의 거짓 감지.
- AMCL 오차가 지도 차분에 주는 영향.
- 실제 멈춤 틈과 접촉.
- controller_server 진행 검사 · 액션 수명과의 맞물림.
- 바퀴 헛돔과 odom · scan 신호(Gazebo에서도 사람 원기둥 장면 R2에서만 났다).
- CPU.

### 7.3 Gazebo에서 상자 놓기

- 두 도구가 있다.
  - `sim_obstacles`(`sim/fleet_gz_sim/fleet_gz_sim/obstacle_node.py`, launch 인자 `obstacles`, `gz.launch.py:296-301`): launch의 자식이라 `GZ_PARTITION`을 받는다. 일정은 시뮬 시각과 지도 연결(`link`, `fraction`)로만 준다(`obstacles.py:22`, `:78-111`). 청소 줄은 연결 위가 아니다.
  - `ref_mover.py`(FollowWall 브랜치 `results/2026-12-02/cleaner_c2c4_gz/ref_mover.py`): 관제 사건을 보고 놓고 치운다. 위치 요청의 응답(`push`)과 Gazebo가 알린 모델 자세(`model`)를 적는다. 따로 띄우면 `GZ_PARTITION`을 같이 내보내야 한다(같은 보고서 11.8.8, `run_all.sh` 고침 `c928fc97`).
- 제안: `ref_mover.py`를 본뜬 판 스크립트(`results/` 아래)에 `line_box` 방식을 둔다. 첫 `CLEAN_LAP_START` 뒤 모든 로봇 중심이 0.35 m 밖일 때 0.08 × 0.08 × 0.25 m 상자를 놓는다(크기는 `sim/fleet_gz_sim/obstacles/v7_corridor_box.yaml`과 같다). 치우는 판은 그 줄의 첫 `CLEAN_OBSTACLE` 뒤 5 s에 치운다. `GZ_PARTITION` · `GZ_IP`를 launch와 같게 내보낸다. 모델 자세가 기록되지 않은 판은 상자가 없던 판으로 보고 다시 돈다(R1이 두 번 놓이지 않은 일, 1.4절).
- 판 끝: main에는 `end_after_clean_laps`가 없다(main에서 grep 0건, FollowWall 브랜치 `sim/fake_robots/fake_robots/judge.py:52-57`에만 있음). 그래서 main에 있는 `clean_max_laps: 1`을 쓴다. 한 바퀴 뒤 집에 서고 `CLEAN_LAPS_END`를 낸다(`cleaning.py:336-349`). 판 스크립트가 그 사건을 보면 판을 끝낸다(8절 밤 진행 가정 5번).
- 시뮬 odom은 50 Hz로 돈다(태그 이름 버그, `pode_sim.urdf.xacro:33`). 실물은 30 Hz다. 끼임 신호는 속도 적분이라 영향이 작다고 본다([추측]).

## 8. 정할 것

아래는 사용자가 정할 것이다. 12-03 밤에는 각 항목의 "밤 진행 가정"으로 2단계(시험 · 구현 · 헤드리스 회귀 · Gazebo 판 준비)를 진행한다. 12-04 아침에 사용자에게 보고하고 확인받는다. 가정이 바뀌면 그 몫의 코드와 기준을 판 전에 고친다.

1. 줄 다리에서 장애물 때문에 막히면 우회 없이 바로 미룰지, 지금처럼 우회부터 할지.
   - 밤 진행 가정: 우회 없이 `clean_obstacle_wait_s` 기다린 뒤 바로 미룬다(제안대로).
2. `clean_obstacle_wait_s` 10 s, 감지 값(2.2절)을 이대로 시작할지.
   - 밤 진행 가정: 제안값으로 한다. 검토 A를 반영한 뒤 값(띠 끝 0.07 m, 덩어리 · 같은 자리 0.10 m, 벽 오차 고침, 끼임 창 3 s · 비율 0.3 · 최소 0.06 m · 유지 1 s)이다.
3. 끼임(`NO_PROGRESS`) 뒤 자동으로 풀지 않고 운영자를 기다릴지.
   - 밤 진행 가정: 자동으로 풀지 않고 운영자를 기다린다(안전 쪽, 4.2절의 `confirm_clear` · `reinstate`).
4. `docs/Pode_계약.md` 4절에 감지기 원천과 `NO_PROGRESS`를 더할지(계약은 사용자 기준).
   - 밤 진행 가정: 계약 문서는 고치지 않는다. 바꿀 안은 4.3절에만 적는다. `fleet_interfaces`도 바꾸지 않는다.
5. Gazebo 청소 혼자 판의 끝 조건.
   - 밤 진행 가정: main에 이미 있는 `clean_max_laps: 1`과 `CLEAN_LAPS_END`를 쓴다(7.3절). `end_after_clean_laps`는 가져오지 않는다.
6. 가장자리 다리 장면(상자를 가장자리 선 위에)을 판정에 넣을지.
   - 밤 진행 가정: 필수 판정에 넣는다(검토 A-5, 기준 G7).

### 9.1 2회차 검토 반영 (12-04 새벽, 주 세션)

- 성공을 미루는 동안에도 하트비트 끊김 · 위치 상실을 먼저 본다(`pode_fsm/core.py` tick). 미룸 동안 끊기면 성공이 아니라 `HEARTBEAT_LOST` · `NAV_ABORTED`다.
- 앞 goal의 늦은 메시지: `pode_fsm`은 FollowPath goal을 보낸 ROS 시각을 적어 두고, 그보다 0.2 s 넘게 뒤에 찍힌 static_watch의 의심 · 진행 없음만 믿는다(`static_flags_fresh`). 장애물 정보는 그대로 쓴다. FollowWall은 끝이 다른 새 goal에서 진행 없음 걸어 둠을 풀고, 걸어 둔 동안은 같은 값을 되풀이해 내므로 정말 걸어 두었으면 다음 메시지로 다시 받는다.
- 관제의 둘러 가는 길: 이미 장애물 점에서 몸 반폭 + 0.02 m 안에 서 있으면, 그 점에 대해서는 지금보다 다가가지 않는 길(칸 반 오차 허용)만 찾는다. 그래서 갇혀 모든 다리를 미루지 않는다. 출발 칸 둘레가 막혀 길이 없으면 지금처럼 `way()`가 ValueError로 미룬다. (`coverage.transit`에 넣었던 최종 거리 검사는 3회차 검토에서 기존 귀환 우회의 `away`에도 걸려 기능을 꺼도 동작이 바뀌는 것이 확인되어 되돌렸다.)
- FollowWall의 장애물 거리 유지는 앞으로 간 만큼(odom `linear.x` > 0)만 줄인다. 후진 · 제자리에서는 줄이지 않는다.

### 9.2 3회차 검토 뒤 남은 결함 (사용자 결정, 더 고치지 않음)

수정 · 검토를 세 번 돌았으므로 규칙대로 아래는 고치지 않고 사용자에게 넘긴다.

- [확정] 진행 없음 필터: 목표 0.15 m 안에서 pode_fsm이 같은 끝점으로 FollowPath를 0.5 s마다 다시 보내고 FollowWall도 걸어 둔 진행 없음을 0.5 s마다 내므로, 두 주기의 위상 차가 계속 0.2 s 밑이면 진짜 진행 없음도 버려질 수 있다. 반대로 controller가 새 goal을 받기까지 0.2 s 넘게 걸리면 앞 goal의 걸어 둔 메시지가 새 goal에 붙을 수 있다. 시각이 0인 메시지는 FollowPath를 한 번 보낸 뒤 늘 버려진다. 메시지에 goal 식별이 없어서 생기는 일이다(메시지에 goal 끝점 · 순번을 싣는 것이 근본 고침).
- [확정] `coverage.transit`이 줄이지 못해 A* 꺾은선을 그대로 돌려줄 때, 그 꺾은선이 비켜 갈 거리를 지키는지는 보지 않는다(기능을 켰을 때만 해당).
- [확정] Gazebo G5(상자 없음, 가장자리 켬)에서 가장자리 다리 중 거짓 진행 없음이 났다(결과 README). [추측] 곧은 벽을 나란히 따라가면 가까운 scan이 거의 바뀌지 않아 scan 변화로 진행을 보는 판정이 맞지 않는다.
