# pode1 트레이 기둥 lidar 거르개 (N15)

pode1의 lidar가 자기 몸의 트레이 기둥을 장애물로 본다. 이 거르개는 **라이다 각도 창 안이고 `tray_max_range_m`보다 가까운 빔**만 costmap용 scan에서 지운다. 기본은 꺼짐이며 로봇에서 돌려 본 적은 없다.

## 1. 이미 있는 측정 기록 (이 값으로 시작하지 않는다)

- 11-26 실물, pode1, scan 20장 (`results/2026-11-26/measure_2026-11-26.md` 7절) [확정: 기록 그대로]. lidar는 base에서 (−0.017, 0), yaw 180°.

| lidar 각 | r (m) |
|---|---|
| −39 ~ −34° | 0.069 ~ 0.074 |
| −30 ~ −26° | 0.075 ~ 0.077 |
| +31° | 0.069 ~ 0.079 |
| +37 ~ +40° | 0.054 ~ 0.061 |

- 11-24: pode2에는 트레이가 없고 0.15 m 안 점이 없다(가장 가까운 점 0.164 m, −39°). 기둥 점은 pode1로 다시 재기로 했다(`results/2026-11-24/measure_2026-11-24.md`).
- 11-26 RL 보고(`docs/report_2026-11-26_rl_tracks.md` 14절)는 **RL 정책 관측**에서 기둥 섹터를 가리는 문제다. 이 거르개는 costmap 입력(`scan_filtered`)만 바꾸고 RL 입력은 바꾸지 않는다 [확정: 코드상 RL은 `scan`을 읽는다].
- 위 20장 값은 pode1 한 대의 한 번 측정이라 **월요일에 다시 재서 정한다**. 이 README의 창 값은 일부러 비워 두었다.

## 2. 무엇을 바꿨나

| 파일 | 내용 |
|---|---|
| `pode/pode_scan_filter/pode_scan_filter/tray_mask.py` | 창 목록 읽기(`parse_windows`)와 지우기(`drop_self_points`). 창 안이고 r < max_range인 유한 빔을 NaN으로. inf·NaN은 건드리지 않음. `lo > hi`면 ±180°를 지나는 창 |
| `pode/pode_scan_filter/pode_scan_filter/node.py` | 파라미터 `tray_windows`(기본 `""`), `tray_max_range_m`(기본 0.0). 창이 비었거나 범위가 0 이하면 꺼져 scan을 그대로 낸다 |
| `pode/pode_nav_config/launch/nav2.launch.py`, `params/tray_filter.yaml` | 인자 `tray_windows`, `tray_max_range_m`. 주면 거르개 노드가 뜨고 두 costmap이 `scan_filtered`를 읽는다. `inf_is_valid`는 켜지 않는다 |
| `tools/real_pode/real_pode.launch.py`, `start.sh` | 환경변수 `TRAY_FILTER=1 TRAY_WINDOWS=... TRAY_MAX_RANGE_M=...` |
| `tools/real_pode/tray_scan_probe.py` | 월요일 측정 도구 |

- 지운 빔을 `inf`가 아니라 `NaN`으로 낸다: costmap이 NaN은 장애물로도, 칸 지우기로도 쓰지 않는다 [추측: Nav2 obstacle layer 동작에 대한 기억이다. 월요일 6단계에서 확인한다]. `inf`면 narrow_strips와 같이 `inf_is_valid`가 켜질 때 그 빔 방향 칸을 지운다.
- 좁은 띠 거르개(`narrow_strips`)와 함께 켜도 된다. 기둥 지우기가 먼저, 띠 거르기가 그 다음이다.
- AMCL은 원래 `scan`을 읽는다(바뀌지 않음).
- 대가: 창 안이고 max_range보다 가까운 곳의 진짜 장애물도 costmap에 안 찍힌다. 창을 기둥만큼만 좁게, 거리를 기둥 거리보다 약간만 크게 잡는 이유다.

## 3. 월요일 현장 확인 절차

준비: 이 브랜치(`feat/tray-pillar-filter-2026-12-06`)를 pode1에 배포한다(실행서 2절 `deploy.sh`. 거르개 코드 `pode_scan_filter`가 로봇에서 빌드되고, `deploy.sh`가 `tools/real_pode` 전체를 로봇 `~/nav2fleet_real/`로 복사하므로 `tray_scan_probe.py`도 함께 간다 [확정: `tools/real_pode/deploy.sh:71`]). pode1을 자유 공간(벽·사람·다른 로봇이 0.5 m 안에 없는 곳)에 세우고, 아래 명령은 로봇의 `~/nav2fleet_real`에서 친다. 다른 로봇에는 아무것도 켜지 않는다.

**측정해야 하는 값: 각도 창(`TRAY_WINDOWS`)과 거리(`TRAY_MAX_RANGE_M`). 둘 다 월요일에 잰 값만 쓴다.**

1. 로봇을 평소처럼 띄운다(거르개는 끈 채). 트레이를 평소 위치에 장착한 상태로.
   ```bash
   cd ~/nav2fleet_real && ./start.sh pode1 <x> <y> <yaw>
   ```
2. 로봇이 선 채로 scan 50장을 받아 가까운 점 덩어리를 본다.
   ```bash
   python3 tray_scan_probe.py --ns pode1 --scans 50 --near 0.25
   ```
   출력의 각도 구간(`angle_lo..angle_hi`, 도, 라이다 scan 각)과 `r min/median/max`가 기둥 후보다. 마지막 줄에 여유(각 1°, 거리 3 cm)를 더한 `TRAY_FILTER=1 TRAY_WINDOWS="..." TRAY_MAX_RANGE_M=...` 제안이 나온다.
   - 덩어리가 없으면 거르개가 필요 없다는 뜻이니 여기서 멈춘다.
   - 11-26 기록과 비슷한 4덩어리(약 −39~−26°, +31~+40°)가 나오는지 본다. 크게 다르면 값을 적용하지 말고 사용자에게 알린다.
3. 같은 자리에서 `--near 0.40`으로도 한 번 돌려, 기둥 말고 가까이 찍히는 것(트레이 가장자리, 케이블)이 더 있는지 본다. 기둥이 아닌 덩어리를 창에 넣지 않는다.
4. 로봇을 내리고(`./stop.sh`) 잰 값으로 pode1에만 켠다. 예(값은 2단계 출력으로 바꾼다):
   ```bash
   TRAY_FILTER=1 TRAY_WINDOWS="<lo,hi;lo,hi>" TRAY_MAX_RANGE_M=<m> ./start.sh pode1 <x> <y> <yaw>
   ```
   값이 틀리면 `start.sh`가 거절한다(`bad TRAY_WINDOWS` 등). pode2·pode3는 환경변수 없이 평소대로 띄운다.
5. 거르개가 잘 떴는지 로그로 본다(`tray_windows`에 창이 찍혀야 한다).
   ```bash
   grep -h "tray_windows" logs/launch_*.log | tail -1
   ```
6. 기둥이 사라졌는지 본다. 같은 자리에서 scan 두 개를 비교한다.
   ```bash
   python3 tray_scan_probe.py --ns pode1 --scans 20 --near 0.25      # 원본 scan: 덩어리가 그대로
   ros2 topic echo --once /pode1/scan_filtered --field ranges | tr ',' '\n' | grep -c nan
   ```
   `scan_filtered`의 nan 수가 2단계 덩어리 빔 수 합과 비슷해야 한다. 그리고 costmap에서 확인한다(rviz 또는 아래).
   ```bash
   ros2 topic echo --once /pode1/local_costmap/costmap --field data | tr ',' '\n' | sort | uniq -c
   ```
   로봇 뒤 몸 둘레에 기둥 때문에 찍히던 칸(100/254)이 없어야 한다 [추측: 값 분포로 보는 것은 거칠다. rviz에서 local costmap을 눈으로 보는 것을 우선한다].
7. 같은 쪽의 진짜 장애물은 아직 보이는지 본다(안전 확인, 빠뜨리지 않는다). 기둥 창이 가리키는 방향(예: 뒤 왼쪽)에서 사람이 상자를 `TRAY_MAX_RANGE_M`보다 멀리(0.4 m, 이어서 0.3 m)에 놓는다. 각각 local costmap에 칸이 찍혀야 한다. `TRAY_MAX_RANGE_M` 안쪽(몸에 붙은 곳)은 일부러 못 보는 곳이다.
8. 로봇을 천천히 몰아(`TRAY_FILTER=1` 상태) 기존에 pode1에만 나던 `collision ahead` 경고가 줄었는지 로그로 본다(`measure_2026-11-26.md`: 첫 판 21회, 둘째 판 6회).
   ```bash
   grep -c "collision ahead" logs/launch_*.log
   ```
9. 끄기: `TRAY_FILTER` 없이 다시 띄운다.
   ```bash
   ./stop.sh && ./start.sh pode1 <x> <y> <yaw>
   ```
   로그의 `tray_windows []`로 꺼진 것을 확인한다. 기본이 꺼짐이라 환경변수를 안 주면 거르개 노드조차 뜨지 않는다(`narrow_strips`도 비었을 때).

판정: 6단계에서 기둥 칸이 사라지고 7단계에서 진짜 장애물이 계속 찍히면 통과. 7단계에서 안 찍히면 즉시 끄고 창과 거리를 줄여 다시 한다.

## 4. 검증 기록 (PC, 이 작업)

- 단위 시험: `pode/pode_scan_filter/test/test_tray_mask.py`(±π 감김, 거리 경계는 미만, NaN·inf, 입력 불변), `test_tray_node.py`(꺼짐이면 scan 그대로, 범위 없는 창은 꺼짐).
- launch·start.sh 시험: `pode/pode_nav_config/test/test_tray_launch.py`, `tools/test/test_real_pode_tray.py`, `tools/test/test_tray_scan_probe.py`.
- 실행 스크립트: `run_tests.sh`(WSL, `~/gg_build/w6-trayfilter`). 결과 숫자는 작업 보고에 적었다.
- 실물·Gazebo에서는 돌리지 않았다.
