# CI 초안: ROS 없이 도는 시험만 (N18)

워크플로: `.github/workflows/unit-tests.yml` (push, pull_request, workflow_dispatch). 기준 커밋 b5b850d8.
이 초안은 GitHub 위에서 한 번도 돌려 보지 않았다. [확정]

## GitHub에서 실제로 돈 결과 (12-06, 주 세션 확인)

- 이 브랜치를 push하자 `push` 트리거로 첫 실행이 돌았다: run `47561071572`, **성공**, 걸린 시간 2분 47초(ubuntu-latest).
- fleet_core 단계: `1993 passed, 7 xfailed in 118.86s`. WSL(부하 있음)의 777 s보다 훨씬 짧아 20분 상한에 여유가 크다.
- tools 단계: `213 passed, 20 skipped, 1 warning in 32.19s`(14개 파일).
  - 로컬(WSL)은 같은 14개 파일이 218 passed · 15 skipped였다. 5개 차이는 러너에 matplotlib가 없어 그림 시험(`test_nav_bench.py` 2 · `test_step_probe.py` 3)이 `importorskip`으로 건너뛴 것이다(Codex 검토 지적, 숫자로 확인). 설치 목록에 matplotlib를 넣었다.
  - 넣은 뒤 다시 돈 run `47561491097`: 성공, fleet_core `1993 passed, 7 xfailed in 163.33s`, tools `218 passed, 15 skipped, 1 warning in 39.25s`로 로컬과 같아졌다.
- 트리거 `push`에 브랜치 거르개가 없다. 지금은 워크플로 파일이 이 브랜치에만 있어 이 브랜치 push에서만 돈다. main에 넣으면 main에서 갈라진 모든 브랜치의 push마다 돈다(정할 것: 그대로 둘지, `main`과 PR로 좁힐지).

## 환경

- ubuntu-latest, Python 3.12 (ROS 2 Jazzy의 Python과 같다). 저장소에 pyproject와 requirements가 없다. [확정]
- 설치는 `pytest pyyaml numpy`뿐이다. 세 개는 `pc/fleet_core/package.xml`의 의존성이다. 버전은 고정하지 않았다.
- pip 캐시는 워크플로 파일 해시를 키로 쓴다. 설치 목록이 바뀌면 이 파일도 바뀌므로 캐시가 새로 만들어진다.
- 비밀 값은 쓰지 않는다. 권한은 `contents: read`다.

## 로컬 확인 결과 (시험 파일은 하나도 고치지 않았다)

WSL은 ROS를 source하지 않은 상태, Python 3.12.3, pytest와 PyYAML과 numpy가 설치된 시스템 Python이다. 다른 작업이 같은 WSL에서 동시에 돌고 있어 시간은 느리게 나왔다. [확정]

### fleet_core (CI에 넣음)

| 환경 | 결과 |
| --- | --- |
| WSL (PYTHONPATH=pc/fleet_core) | 1993 passed, 7 xfailed, 777 s |
| Windows (Python 3.12.10) | 1991 passed, 2 failed, 7 xfailed, 167 s |

- Windows의 실패 둘은 `test_tuck.py::test_the_grid_values_match_the_nav2_maps_and_parameters`와 `::test_the_lane_values_match_the_node_that_marks_it`이다. 오류는 `pathlib`의 `UnicodeDecodeError`로, Windows 기본 인코딩 cp949로 UTF-8 파일을 읽어서 난다. WSL(Linux)에서는 통과했으므로 CI에는 영향이 없다. 시험이 `read_text()`에 인코딩을 주지 않는 것이 원인이다. [추측]
- `fleet_core`는 패키지로 설치되어 있지 않아 `PYTHONPATH=pc/fleet_core`가 없으면 `ModuleNotFoundError`가 난다. 워크플로가 이를 설정한다.
- 777 s는 경합 중 WSL에서 잰 값이고 GitHub 러너에서는 다를 수 있다. `timeout-minutes: 20`을 넣었으니 넘으면 값을 다시 보아야 한다. [추측]

### tools/test (WSL, 파일별)

기준: 실패 0이고 60 s 이하이면 넣는다.

| 파일 | 결과 | 시간 | CI |
| --- | --- | --- | --- |
| test_avoid_regression.py | 19 passed | 1 s | 넣음 |
| test_bag_record.py | 10 passed | 14 s | 넣음 (`fcntl`을 쓰므로 Linux 전용) |
| test_cleaner_defer_sweep.py | 3 passed | 2 s | 넣음 |
| test_follow_wall_bag_check.py | 17 passed, 2 skipped | 3 s | 넣음 |
| test_mppi_timing.py | 25 passed, 4 skipped | 4 s | 넣음 |
| test_nav_bench.py | 39 passed | 14 s | 넣음 |
| test_pode_fsm_cpu_summarize.py | 4 passed | 2 s | 넣음 |
| test_real_rviz.py | 10 passed | 3 s | 넣음 |
| test_script_help.py | 3 passed | 4 s | 넣음 |
| test_situations_table.py | 3 passed | 24 s | 넣음 |
| test_step_probe.py | 38 passed, 9 skipped | 3 s | 넣음 |
| test_sync_nav2fleet.py | 11 passed | 5 s | 넣음 |
| test_triage.py | 31 passed | 9 s | 넣음 |
| test_yield_report.py | 5 passed | 1 s | 넣음 |
| test_aisle_pass_stage.py | 1 skipped | 1 s | 뺌: 전부 건너뜀, 얻는 것이 없다 |
| test_amcl_replay.py | 1 skipped | 1 s | 뺌: 전부 건너뜀 |
| test_coverage_report.py | 1 skipped | 2 s | 뺌: 전부 건너뜀 |
| test_policy_files.py | 1 failed, 3 passed, 1 skipped | 2 s | 뺌: ROS 없는 환경에서 1개 실패. 원인은 보지 않았다 |
| test_real_pode.py | 2 failed, 172 passed, 14 skipped | 278 s | 뺌: 실패 2개, 너무 느림 |
| test_real_pode_rl.py | 7 failed, 76 passed, 9 skipped | 73 s | 뺌: 실패 7개 |

- Windows에서 `tools`를 돌리면 대부분 실패했다. 그 실행은 끝까지 보지 않고 멈췄다. `test_bag_record.py`는 `fcntl` 때문에 Windows에서 수집조차 안 된다. [확정]
- `tools`를 통째로(`pytest tools --ignore=tools/test/test_bag_record.py`) 돌리면 WSL에서 10 failed, 477 passed, 43 skipped, 366 s였다.

## 넣지 않은 묶음

아래는 ROS 모듈(rclpy, launch, geometry_msgs 등)을 가져오는 파일이 있어 이번에 돌려 보지 않았다. 안에 ROS 없이 도는 시험 파일이 있는지는 따로 보지 않았다.

- `pc/fleet_manager`, `sim/fake_robots`, `sim/fleet_gz_sim`, `pode/*/test`, `learning/store_arena`

WSL이나 Gazebo가 필요한 시험은 이 CI에서 다루지 않는다.

## 확인 도구

- 워크플로 YAML은 `yaml.safe_load`로 읽혀 문법이 맞음을 확인했다. `on` 키는 PyYAML에서 `True`로 읽힌다(정상).
- `act`는 설치되어 있지 않아 워크플로를 로컬에서 돌려 보지 못했다.

## 나중에 넓히려면

1. ROS 없이 도는 시험 파일을 더 찾는다. WSL에서 ROS를 source하지 않고 파일별로 돌려 확인한다.
2. 통과하고 60 s 이하이면 `tools` 단계의 파일 목록에 한 줄을 더한다. 새 묶음은 `PYTHONPATH`가 필요한지 먼저 본다.
3. 필요한 패키지는 설치 단계에 한 줄로 더한다.
4. 시간이 길어지면 fleet_core와 tools를 두 job으로 나누어 병렬로 돌린다.
5. ROS가 필요한 시험은 `ros:jazzy` 컨테이너를 쓰는 별도 job으로 두고 이 job과 섞지 않는다.
6. `test_tuck.py`의 cp949 문제는 시험을 고치는 일이므로 이번에는 건드리지 않았다.
