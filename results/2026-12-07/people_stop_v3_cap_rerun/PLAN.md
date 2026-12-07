# G10 상한 칸 재판정 계획 (2026-12-07 학원 PC, 판 전 커밋)

- 무엇: 사람 앞 멈춤(TT-73) 3차 고침의 **상한 칸만** 다시 판정한다. 12-06 G10 상한 칸은 C1을 다섯 판 모두 못 채웠다(`results/2026-12-06/people_stop_v3_gz/README.md` 4절: 플러그인 상한은 선 뒤 9.84 ~ 9.94 s에 걸렸으나 NavigateToPose 행동 트리 복구가 18 s 더 끌었다).
- 이번 고침(사용자 지시 = 권고 A): 사람 앞 상한 실패만 행동 트리에서 복구하지 않는다. 표지는 오류 코드가 아니라 PeopleStop이 내는 상한 표지 토픽 `people_wait_cap`(std_msgs/Bool, TRANSIENT_LOCAL)이고, 트리의 새 조건 `PeopleWaitCapped`가 그것을 읽는다. 사람 앞 멈춤과 0이 아닌 상한을 켰을 때만 트리 사본과 bt_navigator 라이브러리가 바뀐다(끄면 지금과 같다).
- 판 코드: 브랜치 `a1207/g10`의 커밋 `24d6329d`(이 문서의 부모). 판 사슬이 판 앞에 그 커밋 뒤 코드 경로(`pode pc sim interfaces tools/nav_bench`)의 변경이 없는지 본다.

## 1. 칸

| 칸 | 인자(12-06 README 2절 표의 상한 칸 그대로) | 장면 × 판 |
|---|---|---|
| 상한 | `people_stop:=true people_stop_hold:=true people_stop_diag:=true people_stop_ahead:=true people_stop_wait_cap_s:=10 lidar_noise:=0.003`, `BENCH_PEOPLE_DIAG=1`, `BENCH_REPEATS=5`, `BENCH_CONTROLLERS=FollowPathGoal`, 설정 `tools/nav_bench/people_stop.yaml` | `p_long` × 5 |

- 켬 칸 · 끔 칸은 다시 돌지 않는다(지시: 상한 칸만). 그 영향은 결과 README의 남은 지적에 적는다.

## 2. 합격 조건 (기준 문서 그대로, 바꾸지 않음)

`docs/people_stop_v3_criteria_2026-12-06.md` 3절. 판정 도구 `results/2026-12-06/people_stop_v3_gz/cap_check.py --cap 10`(바꾸지 않음).

| 번호 | 기준 |
|---|---|
| C1 | 판마다 status ABORTED이고 7.5 s ≤ (판 끝 − 선 때) ≤ 11.5 s |
| C2 | 판마다 접촉 0, 사람 최소 거리 ≥ 0.05 m |
| C3 | 판마다 `closer_m` ≤ 0.01 m |
| C4 | 판마다 선 뒤 판 끝까지 선 자리에서 0.02 m 넘게 움직이지 않음 |

- 유효 판 ≥ 4이고 C1 ~ C4를 유효 판 모두가 채우면 상한 칸 합격. 손 확인(`tt73_handcheck.py ... on`)에 걸린 판은 유효 판에서 뺀다(`recheck/JUDGING_NOTES.md` 4번).
- G10 종합은 기준 4절대로 켬 칸 합격(12-06 판정)과 상한 칸 합격이 모두일 때다. 켬 칸을 다시 돌지 않으므로 이번 판정은 "상한 칸"만 새로 내고, 종합은 12-06 켬 칸 판정과 묶어 적는다.
- 같은 실패가 두 번이면 멈추고 기록한다. RTF < 0.9인 판은 무효로 적고 다시 돈다(무효 판은 같은 실패로 세지 않는다).

## 3. 도구와 옮긴 차이

- 판 사슬: `run_cap_rerun.sh`(이 폴더). `recheck/run_g10.sh`의 상한 칸(`cell cap ... 5 1 "$ON people_stop_wait_cap_s:=10" p_long`)과 지표 · 판정 줄(`g10_collect.sh`의 상한 칸 줄)을 옮겼다. 판 명령(`tools/nav_bench/run_bench.sh`) · 인자 · 판정 도구 · 기준은 그대로다.
- 옮긴 차이:
  - 경로: WSL `/mnt/c/Users/pjw/...` · `~/gz_runs/people_v3_cap` → 이 PC worktree, 원자료 `/home/ane/gz_runs/a1207pm/G10/people_v3_<판 이름>`, 빌드 `/home/ane/ros2camp/academy_1207_pm/ws_g10`.
  - git: Windows `git.exe`(interop) → 네이티브 `git -C <worktree>`. 코드 검사는 "판 코드 뒤 코드 경로 변경 없음"만 본다(12-06의 run_bench.sh 안전장치 고리 예외는 필요 없어 뺐다).
  - 잠금: WSL 무거운 실행 잠금 폴더 → 이 PC 공용 `flock /home/ane/ros2camp/academy_1207_pm/gz.lock`, `BENCH_LOCK=`(run_bench 잠금 끔, 12-06 사슬과 같음).
  - 도메인 94 → 71. `simenv.sh 71`(LOCALHOST 한정, 디스커버리 서버 변수 unset), 판 전 `precheck.sh 71`.
  - 렌더링: WSL은 `GALLIUM_DRIVER=d3d12`(run_bench.sh가 WSL에서만 넣음). 이 PC는 RTX 2060 하드웨어 렌더링, 소프트웨어 렌더링 변수 없음. 판 로그에 `nvidia-smi`와 렌더링 환경 변수를 적는다.
  - `tools/nav_bench/run_bench.sh`는 저장소에 실행 비트 없이(100644) 들어 있어 `bash`로 부른다(12-07 17:22 첫 시도 `Permission denied`, Gazebo를 띄우기 전에 멈춤. 판은 하나도 돌지 않았다).
  - 더한 것(판정에 쓰지 않음): `rtf_probe.py`가 판 내내 `/clock`과 벽시계를 적어 RTF를 낸다. 판 전 `free -m`. 단위 시험 `test_people_wait_capped`.
  - 빌드 꾸러미 묶음은 12-06과 같다(`--packages-up-to fleet_gz_sim pode_people_stop pode_fsm`, 더해 `pode_nav_config`), `MAKEFLAGS=-j2 --parallel-workers 2 --symlink-install`.
- 결과: `README.md`(이 폴더), 작은 사본은 `runs/`.

## 4. 2회차(고친 코드, 판 전에 더함)

- 판 코드: `f5ce2020`(Codex 2회차 지적 고침). 판 사슬은 `run_cap_rerun.sh f5ce2020 cap2`, 원자료 `/home/ane/gz_runs/a1207pm/G10/people_v3_cap2`.
- 칸 · 인자 · 판정 도구 · 합격 조건은 1 ~ 3절과 같다(바꾸지 않음). Gazebo 차례 이름 G10R(S2 다음), `gz.lock` 안에서 돈다.
- RTF는 판 기록의 `(t_end − t_start) / wall_s`로 판마다 잰다(1회차와 같은 방법). 0.9 밑인 판이 있으면 그 판은 무효로 적고 다시 돈다.
