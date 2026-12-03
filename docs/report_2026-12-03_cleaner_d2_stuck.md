# d2 청소 STUCK 증가 원인 가르기 (H4 켬 65 → 84) — 헤드리스

- 브랜치 `exp/cleaner-d2-stuck-2026-12-03`(바탕 main `0fe2d70a`, H4 병합됨). main에 병합하지 않는다.
- 헤드리스만 쓴다(Gazebo · 로봇 없음). 헤드리스 세계(`fake_robots.world.ZoneWorld`)는 ROS를 쓰지 않아 도메인이 필요 없다.
- 코드 고침 · 기본값 · 기준 변경은 하지 않는다. 고침 후보는 제안만 한다.
- H4 원칙: 운반 로봇의 경로는 정보로만 쓴다. 길 잠금 · 경로 약속은 후보에 넣지 않는다.
- 1~3절(방법)은 돌리기 전에 적고 push했다. 결과는 4절부터 더한다.

## 1. 자료

### 1.1 이미 있는 결과 (main `results/2026-12-02/cleaner_h4/remeasure/`)

- `off_d2.json` · `on_d2.json`(seed 1~20), `extra_d2_seed21_120_off.json` · `extra_d2_seed21_120_on.json`(seed 21~120). 측정 커밋 `e58884d2`(H4 브랜치). `e58884d2..0fe2d70a` 사이에 관제(`pc/fleet_core/.../traffic`) · 헤드리스 세계 · 실행 도구 변경은 없다(`git log`로 확인).
- 판마다 사건 수(`CLEAN_STUCK`, `CLEAN_HOME`, `CLEAN_YIELD` …)와 집 간 까닭 셋(`no_place` = "cannot yield" 포함, `still_meets`, `other`)만 있고, STUCK이 어느 다리 · 어디서 · 왜인지는 없다. 그래서 다시 돌린다.
- 이 자료로 낸 것(돌리기 전): seed 120개 합 STUCK 끔 65 · 켬 84, CLEAN_HOME 끔 106 · 켬 127(모두 "cannot yield"). seed별 켬 − 끔: +2 3개, +1 35개, 0 64개(둘 다 0인 seed 29개, 같은 수로 0보다 큰 seed 35개), −1 14개, −2 4개. STUCK 1번인 seed: 끔 44 · 켬 76.

### 1.2 다시 돌리기

- `results/2026-12-03/cleaner_d2_stuck/stuck_events.py`: 판 하나는 `tools/cleaner_defer_sweep.py`의 `run_one(d2_default, trace=True)`와 같다(운반 로봇 둘 + 청소 로봇 pode3, 집 P-1). 끔 = `clean_band_from_plan: false`, 켬 = `true`. 나머지 파라미터는 기본값.
- d2 seed 1~120, 끔 · 켬 = 240판. 같은 seed는 같은 주문 · 시작이다.
- 판마다 남기는 것: 기존 `--trace` 기록(STUCK 때 청소 로봇 자리 · 단계 · 다음 다리와 그 다리가 막힌 이유 · 운반 로봇 상태), 그리고 더한 것 둘:
  - 청소 로봇의 `CLEAN_HOME` · `CLEAN_STUCK` 때 띠 반사실(2.4).
  - 판의 모든 사건(시각, 로봇, 코드, 내용): `runs/events/<끔|켬>_<seed>.json.gz`.
- 먼저 다시 돌린 seed별 STUCK 수가 1.1의 자료와 같은지 본다. 다르면 둘 다 적고, 분류는 다시 돌린 판으로 한다.

## 2. 분류 기준 (돌리기 전에 정함)

d2는 가장자리 한 바퀴가 꺼져 있어(`clean_edge_every: 0`) STUCK은 `_clean_note_stuck` 하나에서만 난다: 집으로 가기로 한 뒤(`CLEAN_HOME`) 집 다리를 `clean_stuck_s`(5 s) 넘게 못 보내면 낸다(`cleaning.py:1223`). 가장자리 물러나기 STUCK(`cannot back off the edge`)이 나오면 따로 센다.

STUCK 하나마다 아래 넷을 붙인다. 셈은 `classify.py`가 사건 기록과 trace에서 한다.

### 2.1 집으로 간 까닭 (그 STUCK 바로 앞의 `CLEAN_HOME` 내용)

| 표 | 내용 문자열 | 뜻 |
|---|---|---|
| H1 비킬 자리 없음 | `cannot yield to X: no place out of its way` | 후진 다리 · 비킬 다리(`_clean_backup_leg` · `_clean_yield_leg`)가 둘 다 없음 |
| H2 비킬 다리를 못 쥠 | `cannot yield to X: <그 밖의 거절>` | 다리는 있으나 `_clean_take`가 거절 |
| H3 비킨 뒤에도 만남 | `X still meets it N s after yielding` | 비킨 뒤 기다림 시계가 다 됨 |
| H4' 그 밖 | 위에 없는 내용 | |

### 2.2 집 다리를 못 보낸 까닭 (STUCK 순간, 관제가 집 다리를 다시 만들어 본 결과)

`_back_leg` → `_clean_conflict` → 남이 쥔 지점(`grants.blockers`) 차례로 첫 거절 문자열을 쓴다(실제로 쥐지 않는 검사만).

| 표 | 문자열 | 뜻 |
|---|---|---|
| B1 비켜 주는 로봇의 띠를 못 벗어남 | `does not leave X's way` | 집 다리가 비켜 주는 운반 로봇의 띠에서 곧 벗어나지 않음. 켬에서는 이 띠가 실제 경로다 |
| B2 다른 로봇 띠와 만남 | `meets X's way` | |
| B3 운반 로봇이 길 옆에 섬 | `X stands near` | |
| B4 남이 쥔 지점 | `N is held by X`, `cannot take [...] from X` | |
| B5 base | `does not leave X's base`, `X's base passes near` | |
| B6 운반 로봇이 기다리는 지점 | `X waits for [...]` | |
| B7 그 밖 | `no leg`, 공유 구역 아님 등 | |
| B0 막힘 없음 | 빈 문자열 | STUCK 순간에는 순수 검사가 통과(그 tick의 `_clean_take` 거절이거나 막 풀림) |

### 2.3 자리와 H4 관여

- 자리: 청소 로봇의 구역(`Trace.area`: west · middle · south · east)과 가장 가까운 지점.
- 도크 진입로 막다른 곳(11-26 seed 9 꼴): 청소 로봇에서 가장 가까운 지점이 `W_Q` · `N_W` · `X_W` 중 하나이고 0.25 m 안. 그중 B3이면서 길 옆에 선 로봇이 `W_Q`에서 0.15 m 안이면 "seed 9 꼴"로 따로 센다.
- H4 고침 관여: 그 STUCK의 `CLEAN_HOME`보다 30 s 앞부터 STUCK까지 청소 로봇 사건에
  - (가) `gives up the way to ... its way changed, that point is in it`(비키러 가는 끝 자리가 지금 띠 안이라 포기)
  - (나) 그 밖의 `its way changed`(바뀐 길에서 다시 만나 기다림 시계를 새로 잼)
  가 있으면 표시한다.

### 2.4 띠 반사실 (같은 tick, `clean_band_from_plan`만 뒤집음)

- `CLEAN_HOME` 때: 비켜 줄 운반 로봇의 띠를 곧은 선 · 실제 경로로 각각 그려 띠 점 수 · 길이와, 후진 다리 · 비킬 다리가 있는지(쥐기 검사 없이) 적는다. 켬 판의 H1에서 "곧은 선이면 다리가 있었다"의 비율이 높으면, 실제 경로 띠가 비킬 자리를 줄인 것이다.
- `CLEAN_STUCK` 때: 집 다리를 두 띠로 각각 2.2의 검사에 넣어 거절 문자열을 적는다.
- 한 tick만 바꿔 보는 것이라 "그 판이 STUCK을 피했다"는 뜻은 아니다. 판 전체 반사실은 대표 seed에서만 한다(3절).
- 이 검사 중에 실행 도구의 `move_plans.used` 수가 더 올라간다(그 값은 이 분석에 쓰지 않는다).

## 3. 셈과 대표 seed

- seed별 끔 · 켬 STUCK 차이(1.1과 같은 꼴), 2.1 × 2.2 표(끔 · 켬), 구역 · 도크 진입로 · H4 관여 수.
- `CLEAN_HOME` → STUCK 전환율(끔 · 켬): 증가가 "집에 더 자주 감"인지 "집에 간 뒤 더 자주 막힘"인지 가른다. ΔSTUCK ≈ Δ(집 간 수) × 끔 전환율 + 켬 집 간 수 × Δ전환율.
- STUCK 지속: STUCK부터 청소 로봇의 다음 `CLEAN_SENT`까지 초.
- 대표 seed 2~3개: 켬 − 끔이 가장 큰 seed에서 고른다. 켬 판의 STUCK 앞뒤 사건을 시각 순서로 풀어 쓰고, 같은 seed의 끔 판이 같은 때 무엇을 했는지, 처음 갈린 사건을 적는다. 필요하면 12-03 d2 seed 4처럼 정한 시각부터 끈 판으로 판 전체 반사실을 돌린다.
- v7: 1.1과 같은 자료(`off_v7` · `on_v7`, seed 1~120, STUCK 25 · 24)에서 STUCK 자리만 견주고, 늘지 않은 까닭을 지도 차이로 한 줄 적는다.
