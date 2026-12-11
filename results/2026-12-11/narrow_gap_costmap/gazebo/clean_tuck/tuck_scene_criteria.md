# clean_tuck 장면 기록 판 기준 (판 전, 2026-12-11)

사용자 결정(12-11 21:50) 4번의 (2)다. (1)의 결과([`clean_tuck_spins.md`](clean_tuck_spins.md))가 정의대로 "해당"이라 준비했다. 창 3이 잠금 9번 앞, 칸 1 차례에 돌린다.

- **기록용이다. 시연 판정에 쓰지 않는다.** 실행기는 `h4_judge.py`의 시연 판정을 돌리지 않는다. 무효 검사(`--check`)만 쓴다.
- 결과를 본 뒤 이 기준을 바꾸지 않는다.

## 장면

- 사용자가 정한 장면: 청소 로봇이 남쪽 서쪽 진열대 남동 모서리 (1.014, 0.364) 근처에서 운반 로봇에게 clean_tuck으로 비킨다.
- 만드는 방법: H4 장면(`scripts/h4/run_h4.sh`)과 같은 시나리오 · 실행 인자를 쓴다.
  - `gz_v7`, 운반 pode1 · pode2 + 청소 pode3, `sim_dock_stub:=true`, `cleaner_follow_wall:=false`, headless.
  - 새벽 3_on에서 이 장면이 난 것과 같은 조건이다.
  - 제품 코드(pode/ · pc/ · sim/)와 시나리오 파일은 그대로다. 새 동작은 없다. 안전 검사를 완화하지 않는다.
- **시나리오 · 실행 인자로는 비키기 자리(목표 x)를 고를 수 없다.** 관제(`cleaning.py` `_clean_tuck_leg`)가 운반 로봇과 만난 때의 청소 로봇 자리로 정한다. 그래서 억지로 맞추지 않고, 판마다 장면이 생겼는지만 기록한다.
- 앞선 판에서 이 장면이 난 빈도(같은 셈, (1) 결과)는 좁은 틈 판 6판 중 1판(새벽 3_on), 옛 청소 판 11판 중 2판, 옛 main 확인 판 0/1이다. 그래서 3판에서 한 번도 안 생길 수 있다.

## 장면이 생겼나 (판마다 셋 중 하나)

- **장면 생김**: 아래를 모두 채우는 clean_tuck 명령이 있다(`clean_tuck_spins.scene_of`).
  - clean_tuck 구간(결과 전)의 진열대 최소 틈 자리가 남쪽 서쪽 진열대 남동 모서리다.
  - 그 순간 로봇 중심에서 그 진열대까지 실제 거리(유클리드)가 0.15 m 안이다.
    - 판 전 검토 뒤 고침: 처음에는 축마다 0.15 m 상자였다. 그 상자는 모서리 쪽에서 실제 0.198 m까지 통과한다.
    - 최소 틈 셈은 원본 `analyze_gz.py:95`와 같은 상자 조건 그대로 둔다. 장면 판정만 실제 거리로 본다.
    - 거리는 반올림 전 값(`centre_raw`)으로 0.15 m와 비교한다. 1 cm 문턱의 `gap_raw`와 같은 방식이다(판 전 검토 뒤 고침, 둘째).
- **clean_tuck 다른 자리**: clean_tuck은 있었지만 위에 들지 않는다.
- **clean_tuck 없음**.
- **관측 못 함**(판 전 검토 뒤 고침): 장면 생김이 아니고, clean_tuck 구간 가운데 참 자세 표본이 없어 최소 틈을 못 구한 구간이 있다.
- "clean_tuck 다른 자리"와 "clean_tuck 없음"은 "장면 안 생김"으로 따로 센다. 장면이 안 생긴 판은 무효가 아니고 다시 돌지 않는다.
- "관측 못 함" 판은 장면 생김 · 장면 안 생김 어느 수에도 넣지 않고 따로 적는다(판 전 검토 뒤 고침).

## 판마다 기록하는 것

`clean_tuck_spins.py --costmap`이 판 폴더의 `clean_tuck.json` · `clean_tuck.md`에 남긴다. 3판을 합친 표는 `tuck/clean_tuck_table.md`다.

- clean_tuck 명령마다:
  - 보낸 시각, 결과(성공 · 실패 · 끊김), 비키기 목표 (x, y, yaw).
  - clean_tuck 구간 진열대 최소 틈을 결과 전 · 결과 뒤로 나눠 적는다. 시각, 자리, 몸의 가까운 점도 같이 적는다.
  - 결과 전 최소 틈 순간의 pode3 local costmap 칸과 global costmap 칸(진열대 점 · 로봇 중심), 격자 · tf 시각과의 차.
    - bag에 `/pode3/local_costmap/costmap` · `/pode3/global_costmap/costmap` · tf를 넣는다.
    - local은 tf 시각의 참 자세로 odom에 옮겨 읽는다(`shelf_gap_moment.costmap_cells`).
- (1)의 정의(`clean_tuck_spins.md` 맨 위, 3dc19bb54)대로 잰 제자리 회전 구간: 시작 · 끝, 자리, 최소 틈, 몸 점.
- 장면이 생겼나(위 넷 중 하나).
- costmap 종류(좁은 틈 · 옛)는 판 폴더 `run_meta.txt` 첫 줄의 `build=` · `code=`로 정한다. 아는 빌드가 아니면 "모름"으로 적는다. `--kind`로 직접 줄 수도 있다.
  - 판 전 검토 뒤 고침: 처음에는 위 폴더 이름으로 정해, 이 판(`ngc1211_tuck`)이 "옛"으로 찍혔다.
  - 이 판을 `~/gg_build/ngc1211/new/src/install`로 돌리면 "좁은 틈"이다.
- bag 토픽, `run_meta.txt`, 실시간 비(`fleet_check.json`)는 H4 판과 같다.

## 무효 판과 멈춤

- **무효 판**: `h4_judge.py --check`가 까닭을 내면 무효다. 까닭은 fleet_record 없음, MEMSTOP, 실시간 비가 0.9 아래이거나 없음이다.
  - 무효 판은 같은 번호로 한 번 더 돈다.
- **같은 실패가 두 번 나면 멈춘다.** 같은 번호의 두 무효가 까닭 종류를 하나라도 같이 가지면 같은 실패로 보고, 실행기가 끝 코드 4로 멈춘다(`scripts/clean_tuck/tuck_check.py`).
  - 예: 첫 판 MEMSTOP + 실시간 비 미달, 다시 판 MEMSTOP이면 같은 실패다.
  - 판 전 검토 뒤 고침: 처음에는 까닭 목록 전체가 같을 때만이었다.
  - 까닭 종류는 rtf(실시간 비가 0.9 아래이거나 없음) · memstop · fleet_record 없음 · check 실패다. 실시간 비 0.85와 None은 같은 rtf다.
    모르는 까닭은 숫자만 뺀 글로 센다(판 전 검토 뒤 고침, 둘째: 전에는 숫자만 뺀 글이라 "None"과 "0.85"가 다른 까닭이었다).
  - 알려진 종류는 `h4_judge.invalid`가 내는 꼴 그대로(전체 일치)일 때만 묶는다. "MEMSTOPPED x"처럼 접두사만 같은 까닭은 모르는 까닭으로 따로 센다(판 전 검토 뒤 고침, 셋째).
  - 두 까닭을 비교하는 도구가 실패해도 멈춘다(끝 코드 4, 판 전 검토 뒤 고침, 둘째).
  - `--check`가 죽거나 JSON을 내지 않거나, 무효라면서 까닭이 없으면 "check 실패"라는 까닭 하나로 센다. 두 번이면 멈춘다(판 전 검토 뒤 고침).
  - 두 무효가 까닭을 같이 갖지 않으면 그 판은 "판정 못 함"(끝 코드 3)으로 두고 다음 번호로 간다.
- **분석 실패**(판 전 검토 뒤 고침): 무효가 아닌 판은 `VALID`를 쓰고 분석한다. 분석이 성공해야 `DONE`을 쓴다.
  - 분석이 실패하면 끝 코드 5다(3과 겹치면 5).
  - 다시 부르면 그 판은 다시 돌지 않고 분석만 다시 한다(`VALID`는 있고 `DONE`이 없는 판).
  - `DONE` 첫 줄은 `run_tuck analysis v2`이고, `clean_tuck.json` · `scene.txt`가 있어야 끝난 판으로 본다.
    분석 전에 `DONE`을 쓰던 옛 실행기의 표지는 끝난 판으로 보지 않는다(판 전 검토 뒤 고침, 둘째).
  - 판 전 검토 뒤 고침, 셋째:
    - 분석을 시작할 때 `DONE` · `clean_tuck.json` · `scene.txt`를 지운다. 다시 분석이 실패한 판에 옛 판정이 남지 않는다.
    - `scene.txt` · `DONE`을 쓰지 못해도 분석 실패(끝 코드 5)다.
    - 통합 표(`tuck/clean_tuck_table.md`)와 장면 수에는 끝난 판(태그 있는 `DONE`)만 넣는다.
- 실행기 동작(VALID · DONE, 분석만 다시, 끝 코드 5 > 3, 같은 실패 4, 비교 실패 4)은 `scripts/clean_tuck/test_run_tuck.py`가 Gazebo 없이 가짜 판 · 검사 · 분석으로 시험한다.
  시험 고리 `TUCK_HOOK`은 주지 않으면 아무것도 바꾸지 않는다.
  - 판 전 검토 뒤 고침, 셋째: 고리는 잠금 · 가드를 끄므로, 결과 뿌리 `R`을 직접 준 임시 폴더에서만 받는다.
    `R`을 주지 않았거나 `~/gz_runs` 아래면 아무것도 만들기 전에 끝 코드 1로 멈춘다.
- **사용자 결정(12-11 22:00, 세 창 공통 새 규칙) 원문**: "같은 실패가 두 번 나면 멈춘다. 다만 원인이 도구 결함으로 확정되고(근거를 결과에 적음), 고침이 판정 기준 · 제품 코드를 건드리지 않으면 고친 뒤 한 번 다시 돌려도 된다. 다시 실패하면 멈추고 보고한다."
  - 실행기는 멈추기만 한다. 도구 결함인지 정하고 고친 뒤 한 번 다시 돌리는 것은 사람(창)이 한다.
- precheck(도메인이 비었나) · 가드 · MEMSTOP · 25분 한도는 run_h4.sh와 같다. precheck · 가드 실패는 끝 코드 1로 멈춘다.
  - **사용자 결정(12-11 23:29) 원문: "2기가로 문턱낮춰"** — 판 중 메모리 감시(`gz_guard.sh` 감시자)의 Windows 여유 문턱 `GZ_WATCH_WIN_MB`를 4500 → **2048** MB로 낮춘다(안전 검사 완화, 사용자 결정). 코드 기본값은 그대로 두고 실행 명령에서 환경 변수로 준다. 판 시작 전 문턱(`GZ_MIN_WIN_MB` 10000 · `GZ_MIN_WSL_MB` 12000)과 판 중 WSL 문턱(`GZ_WATCH_WSL_MB` 1500)은 그대로다.
    까닭: 오늘 판 네 개(19:54 · 20:31 · 23:09 · 23:23)가 Windows 여유 4.2 ~ 4.4 GB에서 이 감시자에 멈췄다(32 GB 가운데 판 없을 때 여유 약 10 GB, Gazebo가 돌면 WSL이 5 ~ 6 GB 더 잡음).

## 실행

도메인은 89다. 칸 1(`~/ros2camp/.heavy_run.lock`)만 잡는다.

```
HEAVY_SLOT_ONLY=1 ~/ros2camp/heavy_slot.sh env HEAVY_LOCK_HELD=1 GZ_WATCH_WIN_MB=2048 BUILD_DIR=$HOME/gg_build/ngc1211/new/src/install \
  bash <저장소>/results/2026-12-11/narrow_gap_costmap/scripts/clean_tuck/run_tuck.sh 3
```

- 판 폴더: `~/gz_runs/ngc1211_tuck/tuck/{1,2,3}_tuck`. 판 뿌리는 `R`로 바꿀 수 있다.
- `BUILD_DIR`는 재시험 판이 쓴 빌드(`~/gg_build/ngc1211/new/src/install`)다. 다른 빌드를 쓰면 run_meta.txt에 남는다.
- 실행기는 HEAVY_SLOT_ONLY=1과 칸 1 잠금(물려받은 fd)이 없으면 돌지 않는다.
- 예상 시간:
  - 판마다 launch 약 6분(H4 판 325 ~ 359 s) + 판 앞뒤 정리 · 분석 약 1분.
  - 3판이면 약 20 ~ 25분이다. 무효로 다시 돌면 한 번에 약 7분씩 늘어 최대 약 45분이다.
- Gazebo 없이 확인: `BUILD_DIR=... bash run_tuck.sh --dry-run`. 문법, 빌드, 도메인, 도구 파일, `gz.launch.py --show-args`에 있는 인자인지를 본다.
