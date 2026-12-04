# 청소 로봇 끼임(헛돎) 판정 v2: 설계 메모 (Jira TT-75, 2026-12-05)

`docs/design_cleaner_static_obstacle_2026-12-03.md` 3.3절(12-03 판정, 이하 "scan_change 방식")을 대신할 판정이다. 12-03 판정은 코드와 기본값에 그대로 남기고, 새 판정은 `FollowWall.static_watch.progress_mode: match`로만 켠다.
바탕은 `feat/cleaner-static-v2-2026-12-05`(`77f5ffc6`)다. 원인 분석과 재생 숫자는 `results/2026-12-05/cleaner_stall/README.md`에 있다.

## 1. 왜 다시 정하나

- G5 세 판(상자 없음)이 모두 거짓 끼임 의심으로 불합격했다. g5_1은 가장자리 다리가 `NO_PROGRESS`로 끝났다.
- [확정] 원인은 회전 갈래다. 제자리에서 좌우로 흔들며 방향을 맞추면 Σ|w|(왕복을 모두 더한 각)는 3 s에 0.50~0.61 rad로 문턱 0.5 rad를 넘지만, 순 회전은 0.02~0.07 rad라 scan이 거의 그대로다(결과 README 2.1절).
- [확정] 직진 갈래(곧은 벽 나란히 주행)는 G5에서 문턱에 가까이 가지도 않았다((나)/(가) 최소 0.59, 문턱 0.3). 다만 빔별 |Δr| 평균은 끝 벽이 보이지 않는 복도에서 실제 이동에도 작아질 수 있어 근거가 약하다(12-03 설계 3.3절이 이미 적음).
- [확정] g5_1의 `NO_PROGRESS`는 마지막 의심이 풀린 뒤 0.54 s에 온 FollowPath 성공을 결과 즉시 경로(`suspect_grace_s` 1.0 s)가 바꾼 것이다(결과 README 2.2절).

## 2. 요구

- 잡는다: 바퀴는 도는데(odom은 움직임) 몸은 그대로인 헛돎. 직진과 제자리 회전 둘 다.
- 잡지 않는다: 벽을 1~3 cm로 나란히 따라가기, 모서리 돌기, 진열대 틈 지나기, 제자리 회전, 제자리 흔들기, 감속해 서기, 옆을 지나가는 사람.
- 판정 근거가 없으면 "모름"으로 두고 의심하지 않는다.
- 위치 추정(AMCL)에 기대지 않는다. R2에서 AMCL이 odom을 따라가 1.2 m 어긋났다.

## 3. 판정: 처음 · 끝 scan 맞춤 투표 (`progress_mode: match`)

### 3.1 정의

창 `window`(3.0 s)의 처음 scan F와 끝 scan E, 그리고 그 두 scan 시각 사이의 odom 상대 이동 R(F 시각 몸 틀에서 본 E 시각 몸 자세)을 쓴다.

- odom 이동 R: controller가 받는 odom 속도(`computeVelocityCommands`의 `velocity`, 부호 있음)를 주기마다 적분한 자세를 scan 시각에서 이어 붙여(선형 보간) 구한다.
- 두 가설: "그대로 있음"(E 몸 = F 몸)과 "odom대로 움직임"(E 몸 = F 몸 ⊕ R).
- 빔마다: E의 점(`match_range` 3.0 m 안)을 두 가설로 F의 라이다 틀에 옮긴다. 그 점의 방향에서 F의 거리(이웃 두 빔 사이를 선형으로 이음)와 점 거리의 차가 잔차다. 이웃 두 빔 거리 차가 5 cm를 넘거나(가장자리) F에 그 방향 빔이 없으면 그 점은 어느 가설도 가르지 못하므로 버린다.
- 표: 두 잔차 가운데 작은 쪽이 `match_inlier`(0.03 m) 안이고, 두 잔차의 차가 `match_margin`(0.02 m)보다 크면 작은 쪽 가설에 한 표. 둘 다 0.03 m 밖인 점(움직이는 사람, 가려졌던 곳)은 표를 내지 않는다.
- 빔 방향은 360° scan이면 −π..π로 접는다. 360°가 아닌 scan(예: −135°..+135°)은 `angle_min`부터 0..2π로 접은 뒤 빔 범위 안인지 본다. 그래야 `angle_min`에서 180°보다 먼 방향도 쓴다(gtest `MatchVotes.A270DegreeScanUsesEveryDirection`, Codex 1차 검토 3번).
- 이동 방향과 나란한 면에 닿는 빔은 두 가설에서 같은 면 위에 떨어져 잔차가 같으므로 저절로 표를 내지 않는다. 그래서 벽 나란히 주행은 앞뒤 벽 · 진열대 끝 같은 판별 빔으로만 판정한다.

### 3.2 의심 · 진행 없음 · 모름

| 조건 | 결과 |
|---|---|
| 창이 덜 참(처음 scan이 t − 3 s + 0.5 s보다 늦음, odom 기록이 짧음) | 준비 안 됨(의심 안 함) |
| odom 순 이동이 `travel_min` 0.06 m 밑이고 순 회전이 `turn_min` 0.5 rad 밑 | 표를 세지 않음(의심 안 함) |
| 표 수(그대로 + 움직임) < `match_votes` 15 | 모름(의심 안 함) |
| 그대로 표 ≥ `match_stay` 0.8 × 표 수 | 의심 |
| 움직임 표 ≥ 0.8 × 표 수 | 움직임 확인(`moving`) |

- 순 이동을 쓰므로 제자리 흔들기(순 회전 0.02~0.07 rad)는 표를 세지 않는다. 2.1의 G5 원인이 구조적으로 사라진다.
- 의심이 서면 FollowWall은 12-03과 같이 바로 (0, 0)을 낸다. 바퀴가 서면 새 odom 이동이 없으므로, 처음 scan F를 의심이 선 때의 것으로 묶고 끝 scan만 새로 받아 다시 본다. 정말 끼였으면 같은 표가 이어져 `hold` 1.0 s 뒤 진행 없음(걸어 둠)이다. 거짓이었으면(실제로는 움직였으면) 선 자리의 scan이 "움직임"에 맞아 풀린다.
- 끝 scan(창의 마지막 scan)이 지금보다 0.5 s(주기 끊김과 같은 값) 넘게 오래되면 준비 안 됨(모름)이다. 의심 뒤 scan이 끊기면 묶어 둔 처음 scan과 같은 마지막 scan이 같은 표를 되풀이해 1 s 뒤 진행 없음이 되기 때문이다. 모름이면 의심도 풀리고 진행 없음으로 가지 않는다(gtest `MatchWatch.AStaleLastScanIsUnknownAndDoesNotConfirm`, Codex 1차 검토 2번).
- hold는 벽시계가 아니라 scan 시각으로 잰다: 의심을 시작한 판정의 끝 scan 시각부터 새 끝 scan이 hold(1.0 s)만큼 이어져 덮어야 진행 없음이다. 끝 scan 0.5 s 규칙만으로는 의심 0.6 s 뒤 scan이 끊기면 0.4 s 뒤 새 근거 없이 확정되었다(Codex 2차 검토 1번, gtest `MatchWatch.ScansCoveringOnlyPartOfTheHoldDoNotConfirm`).
- 걸어 둠은 12-03과 같이 끝이 다른 새 경로(`setPlan`)나 `reset`에서 푼다.
- controller 주기가 0.5 s 넘게 끊기면(goal 사이, 다른 controller가 몬 동안) 그 동안의 이동은 적분에 없다. 그래서 odom · scan 기록을 비우고 창을 새로 시작한다(R2 63.9 s 거짓 의심의 원인, 결과 README 4절).

### 3.3 지도 맞춤을 고르지 않은 까닭

후보로 받은 "1 cm 지도에 창 처음 자세와 odom 끝 자세로 scan을 맞춤"을 시제품으로 견주었다(결과 README 3절). G5 거짓 의심은 둘 다 0이지만, R2 헛돎 창은 지도 맞춤 182/525, scan 맞춤 525/525였다. 지도 맞춤은 창 처음 추정 자세가 맞아야 하는데, 헛돎 중에는 AMCL이 odom을 따라가 그 전제가 깨진다. scan 맞춤은 위치 추정 · 지도를 쓰지 않는다.

### 3.4 숫자와 근거

| 이름 | 값 | 근거 |
|---|---|---|
| `window` | 3.0 s | 12-03과 같다. 0.12 m/s 헛돎이면 창 안 odom 순 이동 0.36 m |
| `travel_min` · `turn_min` | 0.06 m · 0.5 rad | 12-03과 같다. 0.06 m는 margin 0.02 m의 3배라 판별 빔의 잔차 차가 충분하다 |
| `match_range` | 3.0 m | v7 경기장(2.28 × 1.28 m)의 앞뒤 벽을 늘 넣는다. 먼 빔은 점 간격이 넓어져(3 m에서 약 3 cm) 이음 오차가 커진다 |
| `match_inlier` | 0.03 m | 시뮬 잡음(σ 0.003~0.01 m)과 실물 라이다 잡음(σ 약 0.01 m, [추측])의 3배 안팎 |
| `match_margin` | 0.02 m | 같은 자리 두 scan 잔차 차의 잡음(σ√2 ≈ 0.014 m, σ 0.01 m일 때)보다 크게 |
| `match_votes` | 15 | 640빔 가운데 2 % 남짓. 끝 없는 복도 gtest에서 잡음 표가 15 밑 |
| `match_stay` | 0.8 | G5 정상 창 "그대로" 비율 최대 0.268, R2 헛돎 창 1 백분위 0.984(결과 README 4절). 둘 다에서 0.5 넘게 떨어져 있다 |
| `hold` | 1.0 s | 12-03과 같다 |
| 주기 끊김 | 0.5 s(코드 상수) | 20 Hz 주기의 10배 |

### 3.5 한계

- 끝 벽 · 진열대가 3 m 안에 없는 곧은 복도에서는 판별 빔이 없어 모름이다. 그런 곳의 헛돎은 잡지 못한다(gtest `MatchWatch.WithoutBeamsThatTellTheTwoApartItIsUnknown`). v7 경기장에는 그런 곳이 없다.
- 3 s 창에 odom 순 이동 0.06 m 밑(약 0.02 m/s 밑)인 헛돎은 표를 세지 않는다(gtest `SlipAboveTheTravelFloorIsCaughtAndBelowItIsUnknown`, 0.015 m/s). 12-03과 같은 한계다.
- 순 이동이 0인 헛돎(제자리에서 좌우로 헛도는 것)은 보지 않는다. 이때는 odom 순 이동도 0이라 추정 자세가 목표로 끌려가지 않는다([추측]).
- 부분 헛돎: R2 209.2 s처럼 참 회전이 odom의 32 %면 0.24 s 동안 의심이 섰다. 진행 없음은 hold 1.0 s가 필요하므로 끝나지는 않는다.
- 오프라인 재생은 의심에서 바퀴를 세우는 효과(처음 scan 묶기)를 볼 수 없다. 이것은 gtest(`AStopRightAfterTheSuspicionStillConfirms`, 플러그인 `FollowWallMatchTest`)와 Gazebo 판으로 본다.

## 4. pode_fsm과 맞추기

- 12-03 규칙: 의심 중이거나 마지막 의심 뒤 `suspect_grace_s`(1.0 s) 안에 온 FollowPath 성공은 `NO_PROGRESS`, `static_watch_topic`이 있으면 성공을 `success_hold_s`(0.3 s) 미룬다. 12-03 설계는 1.0 s를 메시지 지연을 덮는 여유라고 적었다. goal이 끝날 때 FollowWall `reset()`이 내는 "의심 끔"이 결과보다 먼저 닿는 경우도 이 여유가 덮는다([추측]: controller_server의 결과 · reset 순서는 Nav2 소스로 보지 않았다).
- 바꾼 것: StaticWatch 메시지에 `moving`(match 방식이 "움직임"을 확인함)을 더했다. pode_fsm은 의심 끔과 함께 `moving`이 참이면 마지막 의심 시각을 지운다. 그래서 움직임을 확인하고 풀린 의심 뒤의 성공은 성공이다(g5_1 경로). `reset()`의 끔은 `moving`이 거짓이고, 12-03 방식은 `moving`을 내지 않으므로 지금 규칙 그대로다. `static_watch_topic`이 없으면(기본) 메시지를 받지 않으므로 바뀌지 않는다.
- 같은 고침 묶음(주 세션 요청, 바탕 병합 Codex 검토): static_watch 늦은 메시지를 거르는 시각을 새 Move · Retreat goal의 첫 SendPath에서만 잡는다(`StaticFlagGate`, `SendPath.goal`). 같은 goal의 다시 보내기(`follow_stale`, 먼 성공 뒤 `_send_rest`) 직전에 찍힌 진짜 의심이 늦게 닿아도 버리지 않는다.

## 5. 플래그

| 자리 | 이름 | 기본 | 켜면 |
|---|---|---|---|
| FollowWall 파라미터 | `FollowWall.static_watch.progress_mode` | `"scan_change"` | `"match"`면 3절 판정. `static_watch.enabled`일 때 다른 값이면 configure가 `std::invalid_argument`로 거절 |
| FollowWall 파라미터 | `static_watch.match_range` · `match_inlier` · `match_margin` · `match_votes` · `match_stay` | 3.0 · 0.03 · 0.02 · 15 · 0.8 | match일 때만 쓴다 |
| StaticWatch 메시지 | `stay_votes` · `move_votes` · `moving` | 0 · 0 · false | match일 때만 채운다 |

- FollowWall은 `obstacle` · `suspect` · `no_progress` · `moving` 가운데 하나라도 바뀌면 메시지를 낸다. 의심이 풀린 주기와 움직임이 보인 주기가 다르면 `moving`만 바뀌기 때문이다(Codex 1차 검토 1번, gtest `FollowWallMatchTest.AChangeOfMovingAloneIsPublished`). 끈 상태와 12-03 방식은 `moving`이 늘 거짓이라 내는 횟수가 그대로다(`FollowWallWatchTest.DrivingNormallyPublishesOnlyOnce`).
- 시뮬에서 match로 바꾸기: `sim/fleet_gz_sim/nav_overrides/cleaner_stall_match.yaml`을 `gz.launch.py ... cleaner_follow_wall:=true cleaner_static_watch:=progress nav_overrides:=<그 파일 절대 경로>`로 준다. 적용 길: `gz.launch.py` `overrides_of`(읽기) → `launch_parts.pode` → `sim_nav_params`가 Nav2 설정에 덮어 params_file로 넘김 → `nav2.launch.py`의 `with_follow_wall`(`pode_nav_params.py`)이 FollowWall 파일 값 위에 그 값을 다시 덮음 → `with_static_watch`가 `enabled`를 켬. 이 마지막 덮기는 이번에 고쳤다(전에는 FollowWall 블록을 파일 값으로 통째로 바꿔 nav_overrides의 FollowWall 값이 사라졌다. pytest `test_the_sim_match_override_reaches_the_cleaner_static_watch`). 실물 launch에 넘기는 길은 아직 없다.

### 5.1 StaticWatch 메시지 바꿈과 옛 bag 읽기

- 필드 셋을 더해 직렬화 꼴(CDR)이 바뀌었다. 이 브랜치 빌드의 메시지 정의로는 바꾸기 전 bag(G5 `~/gz_runs/n4_static/g5_*`, R2 등)의 `FollowWall/static_watch`를 읽지 못한다. [확정] 지금 빌드로 g5_1 bag을 `deserialize_message`하면 `Fast CDR exception deserializing message of type pode_follow_wall::msg::dds_::StaticWatch_`로 실패한다(12-05 다시 확인).
- 옛 bag은 bag에 담긴 정의로 읽어야 한다. mcap bag은 정의를 함께 담는다([확정] g5_1 `bag_0.mcap`에 `float64 scan_change`가 있고 `stay_votes`는 없다). 길 둘: (가) 바꾸기 전 커밋(`77f5ffc6`)의 `pode_follow_wall`을 따로 빌드해 source하고 읽는다, (나) bag의 정의로 푸는 도구(예: `rosbags`)를 쓴다. 다른 토픽(scan, odom, tf, 참 자세, FollowWall/state)은 바뀌지 않았다.
- 이번 분석이 옛 bag을 읽은 방법: `extract.py`는 설치된 메시지 정의(`get_message`)로 푼다. npz 넷을 뽑은 때(WSL 12-05 02:58~02:59)의 `~/gg_build/w5_progress` 빌드는 필드를 더하기 전(설치된 `StaticWatch.idl` 시각 03:37)이라 bag 정의와 같았다. 그래서 읽혔고, 기록 값과 재생 값이 맞았다(결과 README 1절). 지금 빌드로 `extract.py`를 다시 돌리면 위 오류로 멈춘다.

## 6. 시험

- gtest `test_static_watch`: `MatchVotes.*`(같은 scan은 그대로, 옮긴 scan은 움직임, 나란한 벽은 표 없음), `MatchWatch.*`(헛돎 의심 · 진행 없음, 의심 뒤 서도 확정, 벽 1~3 cm 나란히 주행, 실제 회전 · 모서리, 제자리 헛회전 잡음, 제자리 흔들기 안 잡음(12-03 방식은 잡음을 같이 확인), 속도별 실제 주행 · 감속, 서 있음, 창 덜 참, 느린 헛돎 한계, 판별 빔 없음 = 모름, 지나가는 사람, 주기 끊김, 걸어 둠, `moving`).
- gtest `test_static_watch`(Codex 1차 검토 뒤 더함): 끝 scan이 오래되면 모름 · 진행 없음 아님, 270° scan의 모든 방향 쓰기.
- gtest `test_follow_wall`: `FollowWallMatchTest`(플러그인에서 헛돎 → 바로 섬 → 진행 없음, 벽 나란히 주행 의심 없음, `moving`만 바뀌어도 냄, 의심이 먼저 풀리고 다른 주기에 `moving`이 참이 되는 순서에서 두 메시지 모두 냄), 12-03 방식 바른 주행은 한 번만 냄, 모르는 모드 거절. 끈 상태 · 12-03 모드의 기존 시험은 그대로 통과.
- pytest `test_static_watch.py`: g5_1 시각 그대로 `moving` 참이면 성공, 거짓 · 없음이면 `NO_PROGRESS`, 의심 중 `moving`은 무시, 다시 보내기 거르기 3개. `test_ros_static_watch.py`: 노드가 같은 goal 다시 보내기에서 거르기 시각을 그대로 둠.
- pytest `pode_nav_config/test/test_nav_config.py`: 시뮬 nav_overrides의 FollowWall 값이 청소 로봇 static_watch까지 남음.
- 오프라인 재생: `results/2026-12-05/cleaner_stall/replay.py`(C++ `stall_replay`).

## 7. Gazebo 판 기준에 넣을 항목(제안)

판정 기준 문서는 판 전에 따로 커밋한다(공통 규칙). 아래는 제안이다.

1. G5 다시(상자 없음 · 가장자리 켬 · `progress_mode: match`) 3판: 끼임 의심 0, `CLEAN_NO_PROGRESS` 0, 가장자리 다리 4/4. 판정 못 함 규칙(기록 빠짐)은 앞 기준과 같다.
2. R2 꼴(원기둥과 벽 사이 끼임, 감지 끔 `detect: false`) 판: 헛돎 시작(참 자세가 선 때)에서 의심까지 ≤ 3.5 s, 진행 없음까지 ≤ 4.5 s, 그 다리를 완료로 세지 않음, `CLEAN_NO_PROGRESS` 1번.
3. 의심에서 선 뒤 처음 scan 묶기로 진행 없음이 확정되는지(2번 판의 `static_watch` 메시지에서 suspect → no_progress 사이 suspect가 끊기지 않음).
4. 기록: bag에 `/<ns>/FollowWall/static_watch`(새 필드 `stay_votes` · `move_votes` · `moving`), `/<ns>/scan`, `/<ns>/odom`, 참 자세, FollowWall/state를 넣는다. 의심이 서면 그때의 표 수와 참 자세 이동을 판정 출력에 같이 낸다.
5. Pi 4 CPU: match 판정은 scan마다 640빔 × 두 가설 한 번이다(지도 표 없음). 실물 전에 FollowWall 주기 시간을 한 번 잰다([추측]: 12-03 방식과 비슷하거나 작다).
