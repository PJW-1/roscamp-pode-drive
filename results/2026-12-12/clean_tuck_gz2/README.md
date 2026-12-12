# 붙어 서기(clean_tuck) 장면 5판 다시: 틈 0.05 + 통로 끝 회전 검사 + 청소 로봇 길 유지 끔 (사용자 12-12 15:00 지시 D)

이 파일의 1절은 판을 돌기 전에 커밋한다. 결과를 본 뒤 1절을 바꾸지 않는다. 결과는 2절 이후에 더한다.
첫 5판(지시 B)의 기준 · 결과는 `../clean_tuck_gz/README.md`다. 여기서는 B와 달라진 것만 적고, 나머지는 B 1절을 그대로 따른다.

## 1. 판 전 기준

### 1.1 무엇을 보나

- B 5판은 판 전 기준으로 불합격이었다(5판 `CLEAN_LAPS_END` 없음. 주문이 먼저 끝나 판이 닫힌 경우를 기준이 빠뜨렸고, 붙어 서기 항목은 4건 모두 통과). 사용자 결정 (가)로 그 판정은 그대로 둔다.
- 그 뒤 같은 브랜치에 두 가지를 더했다(지시 B · C).
  - `tuck.plan`: 설 자리에서 제자리로 돌 때 FOOTPRINT가 통로 끝 벽 · 진열대 끝까지 포함해 0.02 m 안에 들면 그 자리를 버린다(`../clean_tuck_clear/README.md` 끝 절).
  - 청소 로봇만 Nav2 goal 길 유지(plan_keep)를 끈다: 시뮬 `gz.launch.py cleaner_plan_keep:=false`(기본 true), 실물 `robots.sh`가 청소 로봇에 `PLAN_KEEP=0`.
- 이 판은 그 트리에서 B와 같은 장면을 다시 돌아, 붙어 서기 항목과 고친 (3)을 본다.

### 1.2 판 조건 (B 1.2절과 다른 것)

- 트리: `fix/clean-tuck-clear-1212`에서 이 README를 커밋한 SHA. 제품 코드는 607cf10fb와 같다(그 뒤로는 이 폴더만 바꿈).
  빌드는 그 커밋을 `git archive`로 풀어 `~/gg_build/tuck1212d/install`에 만든다(`build_tuck_d.sh <sha>`, `built_commit.txt`).
- 실행기: `run_tuck_d.sh`(이 폴더, B의 `run_tuck_b.sh` 사본). 바꾼 것:
  - launch에 **`cleaner_plan_keep:=false`**를 더 준다. 운반 로봇 pode1 · pode2는 plan_keep 기본(켬)이다.
  - 결과 뿌리 `~/gz_runs/tuck1212d`, 파티션 `tuck1212d_<pid>`, 판정 파일 `tuck_d.json`, 표 `tuck_d_table.md`.
  - 그 밖(장면 `gz_v7`, 운반 둘 + 청소 pode3, `sim_dock_stub:=true`, `cleaner_follow_wall:=false`, headless, 도메인 89, 칸 1만,
    `clean_max_laps`만 1로 바꾼 사본 `fleet_params_laps1.yaml`, 무효 검사 · memstop 표지, 판 끝 조건, bag 토픽)은 B와 같다.
- 판 수: **5판**(`run_tuck_d.sh 5 1`). 잠금 순서 2번(창 2 팀 dev H4 3판 뒤).

### 1.3 유효 판

B 1.3절과 같다: 무효 검사를 통과하고(`VALID`) 성공한 붙어 서기가 하나 이상인 판. 잴 수 없는 항목이 있으면 "판정 못 함"이고 유효 판 수에 넣지 않는다.

### 1.4 판정 기준 (유효 판마다, 성공한 붙어 서기마다 모두)

판정 도구는 이 폴더의 `tuck_judge.py`(B 도구에서 (3)만 고침)다. 몸 · 진열대 · 벽 기하와 시각 맞추기는 B 1.4절과 같다.

- **(1)** 붙어 서 있는 동안과 떠나며 도는 동안 pode3 FOOTPRINT 진열대 · 벽 최소 틈 ≥ 0.01 m. 구간 정의는 B와 같다.
- **(2)** 비켜 준 운반 로봇이 접촉 없이 지나가고(B 1.4절의 0.40 m 접근 · 0.30 m 이탈 정의, 안 오면 "해당 없음"), BLOCKED 최장 ≤ 10 s. B와 같다.
- **(3) 고침(사용자 15:00 지시).** 판 전체에서 pode3 진열대 · 벽 최소 틈 > 0, pode3와 다른 로봇 사이 최소 틈 > 0이고, 다음 둘 중 하나다.
  - (가) pode3 `CLEAN_LAPS_END`(설명이 "1 laps done"으로 시작)가 있다.
  - (나) 주문이 모두 끝나 판이 닫혔을 때(`summary.json`의 `checks.all_orders_finished` 참이고 `timed_out` 거짓) 청소 로봇이 집(P-1)에 서 있고, pode3 `CLEAN_STUCK` 사건이 0이다.
    집에 서 있음은 다음을 모두 채우는 것이다.
    - fleet_record의 마지막 pode3 `CLEAN_*` 사건이 `CLEAN_AT_HOME`(또는 `CLEAN_LAPS_END`)이고, 그 뒤 pode3에 간 명령이 없다.
    - 마지막 pode3 상태 보고(`on_robot_state`)가 IDLE이다.
    - 마지막 pode3 참 자세가 P-1 (0.12, 0.10)에서 0.08 m 안이다. 0.08은 주차 칸 사이(0.26 m)보다 충분히 작고,
      B 다섯 판에서 집에 선 참 자세는 P-1에서 0.013 ~ 0.040 m였다(판정기 확인 `check_b_runs/`).
- 판정기 확인(판 전): 이 판정기를 B 다섯 판에 돌리면 1 ~ 3판 합격, 4판 붙어 서기 없음, **5판 합격**((나): 307.5 s `CLEAN_AT_HOME`, IDLE, P-1에서 0.013 m, `CLEAN_STUCK` 0)이다.
  B 판정은 바꾸지 않는다(사용자 결정 (가)). 이 확인은 고친 (3)이 뜻대로 도는지 본 것이다.

### 1.5 종합과 그 뒤

- 유효 판 가운데 하나라도 (1) · (2) · (3) 중 하나를 못 채우면 **불합격**, 유효 판이 3판 이상이고 모두 채우면 **합격**, 불합격이 없고 유효 판이 3판 아래면 **판정 못 함**이다.
- 12-12 15:00 세 창 공통 규칙: 판정이 떨어져도 판 전 기준 그대로 기록하고 뒤의 일(지시 E)은 이어서 한다.
  멈추는 것은 같은 일에서 같은 실패가 두 번(도구 · 안전)일 때와 main 병합 조건을 못 채울 때의 병합뿐이다.
  실행기의 무효 판 다시 돌기와 "같은 까닭으로 두 번 무효면 멈춤"은 B와 같다.

### 1.6 기록만 하는 것

- B 1.6절과 같다(자리 · 운반 로봇 · 다가가는 동안 틈 · 사용자 장면 자리 여부, `clean_tuck.json`).
- 판마다 pode3 `CLEAN_HOME`("no place out of its way" 집으로 감) 횟수와 그때 자세(`../clean_tuck_gz/home_events.py`). B 판(0.03 판 포함 0 ~ 3번)과 견준다.
- 청소 로봇이 길 유지를 껐는지: 판 launch 기록의 `cleaner_plan_keep`와 pode3 Nav2가 쓰는 트리(`plan_keep` false면 기본 트리).
