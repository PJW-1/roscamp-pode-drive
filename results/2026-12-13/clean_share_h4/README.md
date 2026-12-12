# clean_share H4 세 판: 실행기와 판정기 (2026-12-13)

새 관제 스위치 `clean_share`(관제 파라미터 파일 키 `clean_share: true`, 기본 꺼짐, 뒤 브랜치에 생김)를 H4 장면
(운반 pode1 · pode2 + 청소 pode3, 지도 v7 `gz_v7`, 출고 8건 + 청소 한 바퀴)에서 Gazebo로 세 판 돌리고 판정하는 도구다.
Nav2 launch 인자는 `cleaner_plan_keep:=false`(청소 로봇만 길 유지 끔)를 준다. 이 폴더를 만들 때는 Gazebo를 띄우지 않았다.

## 파일

| 파일 | 하는 일 |
|---|---|
| `run_cs.sh` | 판 하나(번호 1 ~ 3)를 돈다. `run_h4.sh`의 판 루프를 옮기고 `common.sh`(무거운 작업 잠금 · 메모리 가드 · precheck · ROS 환경)를 source한다 |
| `make_params.py` | 설치본 `fleet_params.yaml` → `clean_share: true` + `clean_max_laps: 1` 사본. 설치본 `FleetParams`에 `clean_share` 필드가 없으면 거절(끝 코드 3) |
| `cs_judge.py` | 세 판 판정. H4 여덟 항목 · D1 ~ D3 · O_IN 막힘은 기존 판정기(`h4_judge.py` · `analyze_h4.py` · `dock_check.py` · `g4_judge.py` · `h4_merge_gate.py`)를 import해 부른다 |
| `side_pass.py` | 옆으로 지나가기 찾기(새 코드, 문턱은 모듈 상수) |
| `test_*.py`, `run_tests.sh` | 시험. `test_old_run.py`는 옛 H4 판 폴더(진짜 bag)에 판정기를 그대로 돌린다 |

## 판 조건

- launch: `ros2 launch fleet_gz_sim gz.launch.py layout:=v7 scenario:=gz_v7 sim_dock_stub:=true cleaners:=pode3 gui:=false rviz:=none
  fleet_record:=true cleaner_follow_wall:=false cleaner_plan_keep:=false fleet_params_file:=<판 폴더>/cs_fleet_params.yaml result_dir:=<판 폴더>`
  (`run_h4.sh`와 다른 것은 `cleaner_plan_keep:=false`와 파라미터 사본의 `clean_share: true`뿐이다. `clean_max_laps: 1`은 `run_h4.sh` 기본과 같다)
- bag 토픽 · 판 끝 조건(summary.json, 또는 출고 8건 + 첫 CLEAN_LAP_DONE 뒤 140 s) · 한도 25분 · 메모리 1500 MB 멈춤은 `run_h4.sh`와 같다.
- 도메인 `CS_DOMAIN`(기본 95, `common.sh` `domain_ok` 70 ~ 99), 칸 1(`~/ros2camp/.heavy_run.lock`)만, 파티션 `cs1213_<pid>`.
- 결과 `~/gz_runs/clean_share_h4_2026-12-13/run<N>`(`R`로 바꿀 수 있다). 판 폴더의 `cs_meta.json`에 도구 커밋, 설치본 `.built_head`,
  파라미터 원본 · 사본 sha256, launch 인자, 도메인 · 파티션을 적는다.
- 판 앞에 멈추는 경우: 잠금 없음 · 칸 1 아님, 설치본 없음, 도메인 범위 밖, 설치본 기본 `clean_band_from_plan`이 true 아님,
  설치본 `gz.launch.py`에 쓰는 인자가 없음, 설치본 `FleetParams`에 `clean_share` 없음, 사본이 두 키 밖에서 다름.

## 판정 (`cs_judge.py`)

- 판마다: H4 여덟 항목(`orders_8_of_8`, `clean_stuck_sum_0`, `wall_shelf_gap_over_0`, `whole_run_touch_0`, `contact_0_in_meetings`,
  `meeting_gap_over_0.034`, `all_robots_idle`, `pode_fsm_deaths_0` = `h4_merge_gate.REQUIRED_ITEMS`에서 시간 항목을 뺀 것),
  도크 D1 ~ D3, O_IN 막힘(청소 로봇이 O_IN 0.40 m 안에 선 초, 시뮬 245 s까지 > 191.6 s = `h4:cleaner_o_in_blocked_gt_191.6`).
  시간 항목(`time:*`, `cleaner_o_in_sum_le_274.5`, `cleaner_o_in_s`)은 기록만 한다. 세 판 합 `h4_judge` overall의 여덟 항목도 본다.
- 옆으로 지나가기 사건: 서쪽 빈 바닥(x 0.0 ~ 0.654, y 0.20 ~ 0.754) 안에서 운반 로봇 중심이 청소 로봇 중심에 0.40 m 안으로
  거리 극소(앞뒤 1.0 s)가 되고, 그때 운반 로봇 ≥ 0.03 m/s · 청소 로봇 ≥ 0.02 m/s(앞뒤 0.25 s 이동)이며,
  그 운반 로봇 이름이 든 관제 `CLEAN_YIELD`가 ± 2 s 안에 없다. 두 로봇 중심이 모두 상자 안이어야 하고,
  청소 로봇 중심이 넓은 곳 청소 줄 넷(v7 줄 0 · 1 · 3 · 4) 가운데 하나에서 0.03 m 안이어야 한다:
  (0.138,0.312)-(0.588,0.312), (0.138,0.413)-(0.588,0.413), (0.138,0.588)-(0.638,0.588),
  (0.138,0.663)-(0.588,0.663). 줄 2(y 0.488)는 넓은 곳이 아니라서 뺐다(H4 판 전, criteria.md 3절). 거리는 0.40 m 이하. 문턱은 모두 `side_pass.py` 모듈 상수.
  참 자세는 판 bag의 `/pode1|2|3/sim/truth`(`analyze_gz.truth`), `CLEAN_YIELD`는 `fleet_record.jsonl`의 `EventOut`(같은 시뮬 시계).
  사건이 1건 이상인 판 = 기능을 본 판. 모든 후보와 조건별 참 · 거짓은 판 폴더 `side_pass.json`.
- 무효 판: `DONE` 없음(`run_cs.sh`가 `INVALID`를 씀) 또는 `h4_judge.invalid`(fleet_record 없음, MEMSTOP, 실시간 비 < 0.9 또는 없음,
  칸 가드 감시자 멈춤). 같은 번호로 다시 돌린다.
- 종합: 확인된 실패(유효 판의 여덟 항목 · D1 ~ D3 거짓, O_IN 막힘, 세 판 합 항목 거짓)가 있으면 **불합격**(끝 코드 1).
  없고 유효 판이 셋이 아니거나 판정 못 한 값이 있으면 **판정 못 함**(2, 무효 · 없는 판 번호를 적음).
  모두 알면 기능을 본 판이 2판 이상이면 **합격**(0), 아니면 불합격(1). 기능을 못 본 판은 "기능을 못 본 판"으로 적는다.
- 판 폴더에 `judge_one.jsonl` · `dock.json` · `g4_run.json`(`g4_queue.sh`와 같은 이름) · `side_pass.json`,
  `R`에 `h4_judge_all.jsonl` · `cs_judge.md` · `cs_judge.json`을 쓴다.

## 명령 (WSL)

설치본은 `clean_share`가 든 커밋을 빌드한 colcon install 폴더다(예: `../../2026-12-12/clean_tuck_gz2/build_tuck_d.sh`처럼 `git archive`로 풀어 빌드).

```bash
cd /mnt/c/Users/pjw/ros2camp/<이 브랜치 작업 사본>/results/2026-12-13/clean_share_h4
I=<install 폴더>
# 설정만 확인(잠금 · Gazebo 없음): 끝 코드 0이어야 판을 돈다
GZ_INSTALL=$I bash run_cs.sh --dry-run 1
# 판 1 ~ 3 (판마다 한 번 부름. 끝 코드 3 = 무효: 같은 번호로 다시 부른다)
HEAVY_SLOT_ONLY=1 ~/ros2camp/heavy_slot.sh env HEAVY_LOCK_HELD=1 GZ_INSTALL=$I bash run_cs.sh 1
HEAVY_SLOT_ONLY=1 ~/ros2camp/heavy_slot.sh env HEAVY_LOCK_HELD=1 GZ_INSTALL=$I bash run_cs.sh 2
HEAVY_SLOT_ONLY=1 ~/ros2camp/heavy_slot.sh env HEAVY_LOCK_HELD=1 GZ_INSTALL=$I bash run_cs.sh 3
# 판정(ROS · 설치본 환경에서, bag을 읽는다)
( source /mnt/c/Users/pjw/ros2camp/wt/w6_env.sh && source $I/local_setup.bash \
  && python3 cs_judge.py ~/gz_runs/clean_share_h4_2026-12-13 ); echo "judge rc=$? (0 합격, 1 불합격, 2 판정 못 함)"
```

시험:

```bash
bash run_tests.sh                                   # 순수 시험
OLD_H4_RUN=~/gz_runs/s1212h4b/h4/3_on OLD_H4_DOMAIN=87 GZ_INSTALL=~/gg_build/tuck1212d/install bash run_tests.sh
```

Windows Git Bash에서는 명령을 스크립트 파일에 적고 `MSYS_NO_PATHCONV=1 wsl -e bash <파일의 /mnt/c 경로>`로 부른다.

## Gazebo 없이 확인하지 못한 것

- `clean_share` 필드가 든 설치본에서의 `--dry-run` 통과와 실제 판(지금 설치본들에는 필드가 없어 거절까지만 확인).
- 판 중 `cs_meta.json` 쓰기, `DONE` · `INVALID` 쓰기, 무효 판 옆으로 옮기기(판 루프 자체는 `run_h4.sh`에서 옮긴 그대로).
- 새 기능 판에서 `CLEAN_YIELD`의 설명 꼴이 지금(`... for podeN ...`)과 같은지. 다르면 ± 2 s 제외가 이름을 못 찾는다.
