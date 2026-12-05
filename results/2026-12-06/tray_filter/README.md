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
| `pode/pode_scan_filter/pode_scan_filter/node.py` | 파라미터 `tray_windows`(기본 `""`), `tray_max_range_m`(기본 0.0). 창이 비었거나 범위가 0 이하 또는 0.15 초과면(오류를 남기고) 꺼져 scan을 그대로 낸다 |
| `pode/pode_nav_config/launch/nav2.launch.py`, `params/tray_filter.yaml` | 인자 `tray_windows`, `tray_max_range_m`. 주면 거르개 노드가 뜨고 두 costmap이 `scan_filtered`를 읽는다. `inf_is_valid`는 켜지 않는다 |
| `tools/real_pode/real_pode.launch.py`, `start.sh` | 환경변수 `TRAY_FILTER=1 TRAY_WINDOWS=... TRAY_MAX_RANGE_M=...` |
| `tools/real_pode/tray_scan_probe.py` | 월요일 측정 도구 |

- 지운 빔을 `inf`가 아니라 `NaN`으로 낸다: costmap이 NaN은 장애물로도, 칸 지우기로도 쓰지 않는다 [추측: Nav2 obstacle layer 동작에 대한 기억이다. 월요일 6단계에서 확인한다]. `inf`면 narrow_strips와 같이 `inf_is_valid`가 켜질 때 그 빔 방향 칸을 지운다.
- 좁은 띠 거르개(`narrow_strips`)와 함께 켜도 된다. 기둥 지우기가 먼저, 띠 거르기가 그 다음이다.
- AMCL은 원래 `scan`을 읽는다(바뀌지 않음).
- 대가: 창 안이고 max_range보다 가까운 곳의 진짜 장애물도 costmap에 안 찍힌다. 창을 기둥만큼만 좁게, 거리를 기둥 거리보다 약간만 크게 잡는 이유다.
- 안전 한도: `TRAY_MAX_RANGE_M`은 0.15 m 이하만 받는다. `start.sh`와 노드(`tray_mask.MAX_TRAY_RANGE_M`)가 모두 그보다 크면 거절한다(노드는 오류를 로그에 남기고 꺼진 채 뜬다). `TRAY_FILTER=1`은 pode1에서만 받는다(`start.sh`가 다른 이름은 거절한다). 창 문법은 `start.sh`와 `parse_windows`가 같다: 숫자는 소수 하나(`1e1`, `+5`, `1..2` 거절), -180~180, 쌍은 `lo,hi`, 공백·탭·줄바꿈은 어디에도 거절.
- ±180° 경계: 창 `170,180`과 `-170,-180` 같은 표기는 같은 방향이면 같은 빔을 잡는다(−180° 빔과 +180° 빔 모두). `lo > hi`는 ±180°를 지나는 창이다.

## 가려지는 자리

**이 거르개는 안전 확인 하나를 느슨하게 한다. 기본은 꺼짐이고, 켤지는 사용자가 정한다(월요일 절차를 마친 뒤에도 사용자 결정).**

- 가려지는 곳은 `각도 창 안 × 거리 r < TRAY_MAX_RANGE_M`인 부채꼴이다. 그 안의 진짜 장애물은 local·global costmap 둘 다에서 사라진다(두 costmap이 같은 `scan_filtered`를 읽는다).
- 위치: 라이다는 base에서 (−0.017, 0), yaw 180°라 라이다 0°가 로봇 뒤쪽이다(`measure_2026-11-26.md` 7절). 기둥은 몸 뒤 왼쪽(라이다 −39~−26° → base y +)과 뒤 오른쪽(+31~+40° → base y −)이다. base 점은 `(−0.017 − r·cosθ, −r·sinθ)`다.
- 발자국: local costmap 발자국(`nav2_params.yaml:323`)은 뒤 끝 x −0.076, 뒤 모서리 (−0.071, ±0.042)다.
- 몸 밖으로 얼마나 나오나(11-26 값 + 여유 1°, 거리 3 cm 기준 계산이다. 월요일에 잰 값으로 다시 계산한다) [확정: 계산, 값은 11-26 기록 기준]:
  - 창 −40~−25°와 30~41°, r < 0.11 m(기둥 r 최대 0.079 + 0.03)이면 뒤 끝(x −0.076)에서 뒤로 **2.4~4.1 cm**, 옆(|y| 0.042)에서 옆으로 **0.4~3.0 cm** 나온다.
  - 상한 0.15 m까지 올리면 뒤로 **5.4~7.7 cm**, 옆으로 **2.1~5.6 cm**다. 상한을 0.15 m로 막은 까닭이다.
- 후진은 이 자리로 다가간다. 뒤로 물러나기(양보 후퇴, 짧은 후진)에서 로봇 뒤 2~8 cm 안에 있는 물체(벽 모서리, 다른 로봇, 사람 발)는 costmap에 안 보인다. 그 뒤로는 라이다 창 밖의 빔으로만 보인다.
- 이 값이 클수록 더 많이 가려지므로, 월요일에 잰 기둥 거리 최댓값에 3 cm 이상 더하지 않는다.

## 가려지는 자리의 NaN 흔적에 대해

- [추측] 창 안이어도 `TRAY_MAX_RANGE_M`보다 먼 빔은 값이 그대로이므로, NaN이 되는 것은 기둥에서 끝나는 빔뿐이다. 기둥 뒤 칸은 지금도 기둥에 가려 안 보이므로 NaN 때문에 새로 생기는 유령 장애물은 없을 것이다. 코드는 바꾸지 않았고, 월요일 6단계에서 RViz로 확인한다.

## 3. 월요일 현장 확인 절차

준비: 이 브랜치(`feat/tray-pillar-filter-2026-12-06`)를 pode1에 배포한다(실행서 2절 `deploy.sh`. 거르개 코드 `pode_scan_filter`가 로봇에서 빌드되고, `deploy.sh`가 `tools/real_pode` 전체를 로봇 `~/nav2fleet_real/`로 복사하므로 `tray_scan_probe.py`도 함께 간다 [확정: `tools/real_pode/deploy.sh:71`]). pode1을 자유 공간(벽·사람·다른 로봇이 0.5 m 안에 없는 곳)에 세우고, 아래 명령은 로봇의 `~/nav2fleet_real`에서 친다. 다른 로봇에는 아무것도 켜지 않는다.

ROS 환경: `start.sh`가 안에서 source하는 환경은 내 셸에 남지 않는다. 로봇에서 `tray_scan_probe.py`나 `ros2` 명령(2·5·6·9단계)을 치는 셸마다 먼저 한 번 친다(`tools/real_pode/env.sh` 1행). 디스커버리 서버를 쓰므로 그래프 전체를 보려면 `SUPER=1`로 읽고, 앞서 뜬 ros2 daemon이 있으면 내린다(`bag_record.sh:52` · `compute_bench.sh:19`와 같은 방법). 그냥 `source env.sh`로 읽은 셸에서는 노드 조회가 실제 노드를 놓칠 수 있다.
```bash
cd ~/nav2fleet_real && SUPER=1 source env.sh && ros2 daemon stop
```

**측정해야 하는 값: 각도 창(`TRAY_WINDOWS`)과 거리(`TRAY_MAX_RANGE_M`). 둘 다 월요일에 잰 값만 쓴다.**

1. 로봇을 평소처럼 띄운다(거르개는 끈 채). 트레이를 평소 위치에 장착한 상태로.
   ```bash
   cd ~/nav2fleet_real && ./start.sh pode1 <x> <y> <yaw>
   ```
   **기준 기록(6단계 비교용)**: 거르개가 꺼진 지금, PC의 RViz에서 `/pode1/local_costmap/costmap`과 `/pode1/global_costmap/costmap`을 열고 로봇 뒤 몸 둘레에 기둥 때문에 찍힌 칸을 스크린샷으로 남긴다(파일 이름에 시각과 "off"). 이 기록이 없으면 4단계로 가지 않는다.
2. 로봇이 선 채로 scan 50장을 받아 가까운 점 덩어리를 본다.
   ```bash
   python3 tray_scan_probe.py --ns pode1 --scans 50 --near 0.25
   ```
   출력의 각도 구간(`angle_lo..angle_hi`, 도, 라이다 scan 각)과 `r min/median/max`가 기둥 후보다. 마지막 줄에 여유(각 1°, 거리 3 cm)를 더한 `TRAY_FILTER=1 TRAY_WINDOWS="..." TRAY_MAX_RANGE_M=...` 제안이 나온다.
   - 덩어리가 없으면 거르개가 필요 없다는 뜻이니 여기서 멈춘다.
   - 제안 거리가 0.15 m를 넘으면 기둥이 아닌 것이 섞인 것이다. 적용하지 말고 사용자에게 알린다.
   - 11-26 기록과 비슷한 4덩어리(약 −39~−26°, +31~+40°)가 나오는지 본다. 크게 다르면 값을 적용하지 말고 사용자에게 알린다.
3. 같은 자리에서 `--near 0.40`으로도 한 번 돌려, 기둥 말고 가까이 찍히는 것(트레이 가장자리, 케이블)이 더 있는지 본다. 기둥이 아닌 덩어리를 창에 넣지 않는다.
   **켜기 전 확인(문)**: 현장 책임자가 "이 확인을 한다"고 정했는가(안전 확인 하나를 느슨하게 하는 임시 시험, pode1 한정)? 아니면 여기서 멈춘다. 4단계로 가지 않는다.
4. 로봇을 내리고(`./stop.sh`) 잰 값으로 pode1에만 켠다. 예(값은 2단계 출력으로 바꾼다):
   ```bash
   TRAY_FILTER=1 TRAY_WINDOWS="<lo,hi;lo,hi>" TRAY_MAX_RANGE_M=<m> ./start.sh pode1 <x> <y> <yaw>
   ```
   값이 틀리면 `start.sh`가 거절한다(`bad TRAY_WINDOWS` 등. 창에 공백·탭·줄바꿈은 어디에도 못 쓴다: `-39,-26;31,40`). `real_pode.launch.py`를 직접 띄워도 pode1이 아니면 launch가 시작을 거절하고, 노드도 `/pode1` 밖이면 오류를 남기고 꺼진 채 뜬다. pode2·pode3는 환경변수 없이 평소대로 띄운다.
5. 거르개가 잘 떴는지 파라미터로 본다(실물 launch는 로그 수준이 warn이라 시작 INFO 줄은 안 보이고, `logs/launch_*.log`에는 옛 실행이 섞일 수 있다). 노드 이름은 `/pode1/scan_filter`다(`nav2.launch.py`의 `name="scan_filter"`, namespace pode1).
   ```bash
   ros2 node list | grep -x /pode1/scan_filter
   ros2 param get /pode1/scan_filter tray_windows
   ros2 param get /pode1/scan_filter tray_max_range_m
   ```
   값이 잰 값과 같아야 한다. 범위가 0.15 m를 넘거나 0 이하면 노드가 오류를 남기고 꺼진 채 떠, 파라미터는 보여도 지우지 않는다. 그 오류는 로그 수준과 상관없이 ERROR로 나오므로 `grep -h "tray filter off" logs/launch_*.log`(가장 최근 파일만: `ls -t logs/launch_*.log | head -1`)로도 본다.
6. 기둥이 사라졌는지 본다. 같은 자리에서 scan 두 개를 비교한다.
   ```bash
   python3 tray_scan_probe.py --ns pode1 --scans 20 --near 0.25      # 원본 scan: 덩어리가 그대로
   ros2 topic echo --once /pode1/scan_filtered --field ranges | tr ',' '\n' | grep -c nan
   ```
   `scan_filtered`의 nan 수가 2단계 덩어리 빔 수 합과 비슷해야 한다(참고). **판정은 RViz로만 한다**: PC에서 RViz를 열고 `/pode1/local_costmap/costmap`과 `/pode1/global_costmap/costmap`을 보며, 로봇 뒤 몸 둘레에 기둥 때문에 찍히던 칸이 없는지 눈으로 본다. 켜기 전(1단계)과 켠 뒤를 같은 자리에서 비교한다.
   - 참고, 판정에 쓰지 않음: `ros2 topic echo --once /pode1/local_costmap/costmap --field data | tr ',' '\n' | sort | uniq -c`로 값 분포를 볼 수 있으나 칸의 위치가 사라져 기둥 칸인지 알 수 없다.
7. 같은 쪽의 진짜 장애물은 아직 보이는지 본다(안전 확인, 빠뜨리지 않는다). 기둥 창이 가리키는 방향(예: 뒤 왼쪽)에서 사람이 상자를 `TRAY_MAX_RANGE_M`보다 멀리(0.4 m, 이어서 0.3 m)에 놓는다. 각각 local costmap에 칸이 찍혀야 한다. `TRAY_MAX_RANGE_M` 안쪽(몸에 붙은 곳)은 일부러 못 보는 곳이다.
8. 로봇을 천천히 몰아(`TRAY_FILTER=1` 상태) 기존에 pode1에만 나던 `collision ahead` 경고가 줄었는지 로그로 본다(`measure_2026-11-26.md`: 첫 판 21회, 둘째 판 6회).
   ```bash
   grep -c "collision ahead" logs/launch_*.log
   ```
9. 끄기: `TRAY_FILTER` 없이 다시 띄운다.
   ```bash
   ./stop.sh && ./start.sh pode1 <x> <y> <yaw>
   ```
   꺼진 것은 노드가 없는 것으로 확인한다(`narrow_strips`도 비었으면 거르개 노드가 안 뜬다).
   `start.sh`는 launch가 다 뜨기 전에 돌아온다. 그래서 pode1이 IDLE이 된 뒤(실행서의 IDLE 확인과 같음) 조회하고, 같은 조회에서 pode1의 다른 노드(`/pode1/controller_server`)가 보일 때만 "없음"을 믿는다. 조회가 성공해도 디스커버리 연결이 틀리면 빈 목록이 나올 수 있기 때문이다.
   ```bash
   if names=$(ros2 node list 2>/dev/null) && printf '%s\n' "$names" | grep -qx /pode1/controller_server; then
     if printf '%s\n' "$names" | grep -qx /pode1/scan_filter; then echo "scan_filter present"
     else echo "query ok (controller_server seen), /pode1/scan_filter absent: off"; fi
   else echo "ros2 query FAILED or graph incomplete: cannot tell (SUPER=1 source env.sh? IDLE yet? domain?)"; fi
   ```
   마지막 줄이 나오면 꺼졌다고 보지 않는다.
   `narrow_strips`를 쓰는 실행이면 노드는 남으므로 `ros2 param get /pode1/scan_filter tray_windows`가 빈 문자열이어야 한다.

판정: 6단계에서 기둥 칸이 사라지고 7단계에서 진짜 장애물이 계속 찍히면 통과. 7단계에서 안 찍히면 즉시 끄고 창과 거리를 줄여 다시 한다.

## 4. 검증 기록 (PC, 이 작업)

- 단위 시험: `pode/pode_scan_filter/test/test_tray_mask.py`(±π 감김, 거리 경계는 미만, NaN·inf, 입력 불변), `test_tray_node.py`(꺼짐이면 scan 그대로, 범위 없는 창은 꺼짐).
- launch·start.sh 시험: `pode/pode_nav_config/test/test_tray_launch.py`, `tools/test/test_real_pode_tray.py`, `tools/test/test_tray_scan_probe.py`.
- 실행 스크립트: `run_tests.sh`(WSL, `~/gg_build/w6-trayfilter`). 결과 숫자는 작업 보고에 적었다.
- 실물·Gazebo에서는 돌리지 않았다.
