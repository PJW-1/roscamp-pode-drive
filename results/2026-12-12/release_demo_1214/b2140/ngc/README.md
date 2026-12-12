# 좁은 틈 costmap 회귀 판 도구 (2026-12-11, 집 PC WSL)

local costmap 1.25 cm · 창 2 m, 시뮬 전역 지도 기본 a1(1 cm), 전역 발자국 11.2 cm 변경의 Gazebo 회귀를 네 장면 × 3판으로 돌린다.
도구만 있다(판 결과는 아직 없음). 판정 규칙은 원본 도구 그대로이고 경로 · 도메인 · 환경 변수 · 잠금만 바꿨다(파일 머리말에 원본과 바꾼 점).

## 실행 (WSL, 무거운 작업 잠금 안)

```bash
S=/mnt/c/Users/pjw/ros2camp/wt/ngc-tools-1211/results/2026-12-11/narrow_gap_costmap/scripts
flock ~/ros2camp/.heavy_run.lock env HEAVY_LOCK_HELD=1 BUILD_DIR=$HOME/gg_build/ngc1211/new/src/install bash $S/run_all.sh
```

`R`(기본 `~/gz_runs/ngc1211`), `N`(3), `SCENES`("g4 h4 lap cart"), `SRC_ROOT`(cart 설치 확인, 기본 `/mnt/c/Users/pjw/ros2camp/wt/ngc-1211`),
`GZ_CHECK_INSTALL=0`, `CODE`(run_meta에 적을 커밋). 실행기는 잠금을 잡지 않고 `HEAVY_LOCK_HELD=1`과 `flock -n` 실패로 쥐어져 있는지만 본다.
Git Bash에서는 위 명령을 스크립트 파일에 적어 `MSYS_NO_PATHCONV=1 wsl -e bash <파일>`로 돌린다.

| 장면 | 실행기 | 원본 | 도메인 | 판정 | 무효 판 |
|---|---|---|---|---|---|
| 운반 왕복 G4 | `g4/run_g4.sh` | 12-10 `team_dev_sync/scripts/gz1.sh` | 76 | `g4/judge_gz.py` 6항목 | RTF < 0.9 · 없음: 두 번까지 다시 |
| H4 장면(켬) | `h4/run_h4.sh` | 12-02 `cleaner_h4/gz/run_h4.sh` full | 77 | `h4/h4_judge.py`(기준 문서 2절 + G4 세 항목) | fleet_record 없음 · MEMSTOP · RTF < 0.9: 두 번까지 다시 |
| 청소 한 바퀴 | `lap/run_cell.sh lap main 3` | 12-10 rotate-safe `scripts/` | 78 | `lap/rs_judge.py` R1 ~ R5 · 참 덮음 | RTF < 0.9: 두 번까지 다시(원본 규칙) |
| 옆면 카트 NavFn | `cart/run_cart.sh` | 12-10 `lattice_gz4/run_gz.sh` | 79 (판 전 확인 149) | `cart/gz_summary.py` | 불완전 launch: 한 번 더(원본 규칙) |

모든 판: headless, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, `GALLIUM_DRIVER=d3d12`, 장면마다 고유 `GZ_PARTITION`, 판마다 `DONE`(cart는 `done`),
판 뒤 `gz_guard_post`(사슬 표지 `GZ_CHAIN`이 붙은 남은 프로세스 정리). 끝에 `summary.py`가 `R/summary.md`(판 결과와 기존 값 열)를 쓴다.
