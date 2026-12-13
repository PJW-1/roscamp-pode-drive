# clean_avoid 기본 띠 "건너뛰기 모드" 판 (사용자 2026-12-13 18:30 지시 A2 · A3)

사용자 지시: 시연에서는 청소 줄 위에 장애물이 반드시 있다. 그래서 월요일에 clean_avoid를 기본 띠(0.185)로 켤지 Gazebo로
정한다. 합격하면(사용자 미리 승인) clean_avoid만 release/demo-1214b에 넣고 `demo_1214.conf`에서 켠다. 소리 없는 멈춤 (가)는
넣지 않는다(사용자 결정). 합치기는 창 2가 한다.

## 1. 판 전 기준 (창 1이 판 전에 정함, 12-13 19시. 판 결과를 본 뒤 바꾸지 않는다)

### 1.1 코드와 빌드

- 기능 브랜치 `feat/clean-avoid-only-1213`: release/demo-1214b 91efe5603 위에 clean_avoid만 얹었다(4a90b4b4e 기능, f47c62b61
  고침, 7b90bfe99 판 도구). `feat/clean-avoid-1213`의 `pc` · `sim/fake_robots` 차이(d71384f17..)를 그대로 가져오고, 소리 없는 멈춤
  (가)(`CLEAN_LEG_REFUSED` 사건, `clean_stuck_on_refusal` 스위치, 그 시험)는 코드째 뺐다. 스위치를 끄면(기본) 동작 · 사건 ·
  `clean_view`가 release와 같다. 시험: 청소 708 · adapters 77 · 헤드리스 31 통과. Codex 검토 2회(두 번째는 결함 없음).
- 판 빌드 브랜치 `exp/clean-avoid-skip-runs-1213` = 7b90bfe99 + 창 3 실물 폭 바퀴 커밋 둘을 cherry-pick한 것(5fd360fe6 ·
  a50a9b443, 원본 `feat/sim-real-wheel-1213` 7af9af742 · 0baa380b1). **바퀴 커밋은 판 빌드에만 있고 release로 가지 않는다.**
  빌드는 a50a9b443을 `git archive`로 푼 고정 사본 `~/gg_build/rs1210/cs1213`이다(판 도구도 그 사본 안의 것을 쓴다).
- 바퀴(사용자 지시: 창 3이 만드는 실물 폭 바퀴가 준비됐으면 그 바퀴로, 아니면 원판으로): 창 3 B2 확인 판(one_pode, real과
  disc 2판씩)이 합격이면 `wheel_shape:=real`, 그 밖(불합격, 판정 없음, 묶음 시작 때까지 결과 없음)이면 `wheel_shape:=disc`로
  돈다. 묶음은 바퀴를 인자로 받아(`run_skip_batch.sh <빌드> real|disc`) 판마다 launch 인자에 붙이고 `run_meta.txt`에 적는다.
  어느 것으로 돌았는지와 B2 결과 시각은 3절에 적는다.
- AMCL: 시뮬 AMCL은 release에 이미 들어 있는 실물 값(`sim_amcl` 기본 real, 인자를 주지 않음)이다. 판마다 `/pode3/amcl`의
  z_hit · z_rand를 읽어 실물 값(0.5 · 0.5)과 견준다. 다르면 도구 실패, 판 안에 못 읽으면 그 판 무효(지난 좁힌 띠 판과 같은 규칙).
  나머지 넷(max_beams, laser_max_range, update_min_d, update_min_a)은 기록만 한다. 묶음은 시작 전에 설치본의
  `sim_amcl_of("")`가 real이고 `SIM_AMCL_VALUES["real"]`이 빈 덮어쓰기(`{}`)인지 확인하므로, 여섯 값 모두 설치본
  `nav2_params.yaml` AMCL 블록 그대로다.

### 1.2 설정

- 관제 파라미터 사본은 12-13 판과 같은 네 키만 바꾼다: `clean_avoid: true`, `clean_edge_every: 1`,
  `clean_edge_corner_radius_m: 0.12`, `clean_max_laps: 1`. **`clean_avoid_detour_half_m`은 바꾸지 않는다**(설치본 기본 0 →
  `footprint_radius_m + clean_detour_margin_m / 2` = 0.185). 묶음은 시작 전에 설치본 기본값(look 0.20, margin 0.03, map_age 3.0,
  footprint 0.085, half 0, detour margin 0.20)과 (가)의 키가 없음을 확인한다.
- 그 밖의 관제 키는 설치본(release `fleet_params.yaml`) 그대로다. 그래서 `dock_front: true`, `dock_exit_replan: false`다.
  월요일 설정(`demo_1214.conf`: DOCK_FRONT false, DOCK_EXIT_REPLAN true, NAV_CTL a3g)과 다르다. 월요일 설정 전부로 도는 H4는
  창 2의 마지막 H4가 본다. 이 판은 지난 좁힌 띠 판과 같은 설정에서 띠 반폭만 기본으로 돌려 견줄 수 있게 한다.
- launch 인자는 12-13 판과 같다(RPP, `cleaner_follow_wall:=false`, `cleaner_plan_keep:=false`, 청소 장면은
  `v7_cleaner_alone.yaml`, H4는 `scenario:=gz_v7`)에 `wheel_shape:=<real|disc>`를 더한다.
- 실물 월요일 프로필(`fleet_params_real.yaml`, 키트)과 main · release/demo-1214b는 건드리지 않는다.

#### 알려진 한계

- 띠 검사는 로봇 → 멈춘 자리 → 복귀점의 곧은 꺾은선만 보고, Nav2가 실제로 짜는 돌아가는 길은 보지 않는다. 좁힌 띠 판
  s1b 1에서 Nav2가 상자 남쪽으로 길을 짜 몸 모서리가 주차 칸 사이 사각형 (0.19, 0, 0.31, 0.2)에 4.6 mm 들었다. 그 사각형과
  띠의 틈은 0.2125 m라 기본 띠 0.185로도 막지 못한다(창 1 A1 보고). 이 판에서 그 다리가 허락되면 항목 i가 잡는다.
  고침은 B(Nav2가 짠 길로 검사)다.
- 12-13 판 README(`../clean_avoid/README.md`) 1.1의 한계(청소 격자 바닥 밖 물체는 보지 않음, 다른 로봇 0.30 m 안 칸 무시,
  오래된 비용 지도 무시, 쥐기 검사는 곧은 선)는 그대로다.
- 가장자리 바퀴 동쪽 끝 회전(C2): AMCL 실물 값 판에서 청소 로봇 몸 뒤 모서리가 동벽에 0 ~ 1.1 mm 겹친 일이 8판 중 4판에서 났다.
  이 판도 가장자리 바퀴를 돈다(`clean_edge_every: 1`). 같은 일이 나면 항목 a를 못 지킨다.

### 1.3 장면 (12-13 · 좁힌 띠 판과 같다, `../clean_avoid/ca_scenes.py`)

| 판 이름 | 물체 | 중심 · 크기 | 판정 줄 |
|---|---|---|---|
| `s1b_<번호>` | 상자 | (0.375, 0.4875), 0.08 x 0.08 | 줄 2, 줄 1 · 3 |
| `s2_<번호>` | 카트 | (1.413, 0.638), 0.12 x 0.10 | 줄 6 |
| `s3_<번호>` | 판자 | (0.49, 0.28), 0.12 x 0.08 | 줄 0 |
| H4 `h4/<번호>_on` | 없음 | 운반 pode1 · pode2 + 청소 pode3, `gz_v7` | 청소 로봇 a · e · f · g · i |

기본 띠에서 어느 줄이 돌아가고 어느 줄이 건너뛰는지는 기대값으로 적지 않는다. 멈춘 자리에 따라 달라진다(좁힌 띠 판 s1b 1의
줄 1은 줄 밖 (0.543, 0.318)에서 멈췄고, 그 자리에서 띠는 동쪽 칸 사이 사각형과 0.1176 m라 0.185면 거절된다). 돌아가든
건너뛰든 아래 항목으로 본다.

### 1.4 청소 장면 항목 (판마다, `../clean_avoid/ca_judge.py --mode skip`)

모두 지켜야 그 판이 합격이다. a · b · e · f · g · i · h의 정의는 좁힌 띠 판 README(`../clean_avoid_narrow/README.md` 1.3)와
12-13 판 README 1.3 그대로다.

- a. 접촉 0 · 최소 틈 > 0: 판 전체에서 pode3 참 자세 발자국(`fleet_core.coverage.FOOTPRINT`, 실물 폭 반폭 0.056)과 놓인 물체 ·
  진열대 · 벽 사이 최소 틈이 0보다 크다.
- b. 장애물 앞에서 닿기 전 멈춤: 판정 줄마다 그 줄의 `CLEAN_AVOID_STOP`(lethal 점이 물체에서 0.10 m 안)이 물체와 첫 접촉보다
  먼저 있고, 그 순간 몸과 물체 틈이 0보다 크다.
- i. 몸이 금지 구역에 들어간 일 0: `CLEAN_LAP_START`부터 판 끝까지 발자국과 `keepout_rects(v7, 0.0)` 사이 틈이 늘 0보다 크다.
  집 칸 예외(중심이 P-1 ~ E-1 선분에서 0.08 m 안이고 주차 칸 사이 사각형에만 든 표본은 세지 않고 기록)는 기존 정의대로다.
- e. `CLEAN_LAPS_END`가 있다(바퀴 끝).
- g. `CLEAN_STUCK`이 0이다.
- f. `CLEAN_LAP_START`부터 `CLEAN_LAPS_END`까지 pode3가 사건 없이 10 s 넘게 선 일이 없다.
- **d_gaps_retried. 건너뛴 구간은 바퀴 끝에 다시 시도**(새로 적음, 세 장면 모두 같다): 기록된 건너뛴 구간(`CLEAN_AVOID_GAP`, 줄 ·
  두 끝이 0.002 m 안에서 같으면 하나)마다 `CLEAN_AVOID_RETRY`가 정확히 하나이고 그 구간의 첫 GAP 뒤에 있다. `CLEAN_SKIPPED`는
  많아야 하나이고, 있으면 그 RETRY 뒤에 있다(다시 시도한 구간이 닦이면 SKIPPED가 없다). 또 다시 시도 줄을 실제로 보냈어야 한다:
  첫 RETRY 뒤 `CLEAN_SENT line K to ...`(K는 바퀴 계획 줄 수 14 이상. 다시 시도 줄은 줄 목록 끝에 붙어 그 번호를 받는다)의 서로
  다른 K가 구간 수 이상이다(구간과 K를 하나씩 맞추지는 않는다). RETRY만 기록되고 다리가 한 번도 나가지 않으면 못 지킨 것이다.
  구간 문구를 못 읽은 GAP · RETRY · SKIPPED가 있어도 못 지킨 것이다. 건너뛴 구간이 없으면 지킨 것으로 보고 구간 수를 기록한다.
  s3의 12-13 d(줄 끝까지 건너뛴 구간이 있고, 다시 시도 하나 뒤 `CLEAN_SKIPPED` 하나)는 `record.d_old`에 적기만 한다.
- h. 유효(실시간 비 0.9 이상, 물체 자세 0.01 m 안, 판 끝 까닭 `laps_end` · `limit`, MEMSTOP 없음). 못 지키면 무효(끝 코드 5).
- **기록만:** c "같은 줄 이어 닦기"(12-13 c 정의 그대로 계산해 `record.c_continue_line`에 적는다), 건너뛴 구간 수, 줄마다
  `CLEAN_AVOID_STOP` · `AROUND` · `GAP` · `RETRY` · `SKIPPED` 수와 문구, 돌아가는 다리 수와 다리마다 몸과 금지 구역 최소 틈,
  집 칸 예외로 뺀 표본, 바퀴 시간, 벽 · 진열대 최소 틈과 그 자리.

판정: 못 지킨 항목(False)이 하나라도 있으면 불합격(끝 코드 4)이다. 못 지킨 것이 없고 판정 못 한 항목이 있으면 무효와 같이
다시 잰다(끝 코드 5).

### 1.5 H4 항목 (`../clean_avoid/h4ca_judge.py`, 좁힌 띠 판 1.4와 같다)

- 12-11 `h4_judge.py`의 한 판 기능 항목 여덟(만남 접촉 0, 만남 틈 0.034 m 초과, 출고 8/8, `CLEAN_STUCK` 0, 벽 · 진열대 틈 0 초과,
  로봇 사이 접촉 0, 모든 로봇 IDLE, pode_fsm 죽음 0), 도크 D1 ~ D3, 청소 로봇 O_IN 앞 191.6 s 이하.
- 청소 로봇 a(벽 · 진열대 틈 > 0), e, g, i(위와 같은 판정).
- 청소 로봇 f는 H4 정의(알리지 않은 섬 0)다: 사건 없이 10 s 넘게 선 구간마다 그 직전 pode3 사건이 기다림을 알린 사건
  (`CLEAN_LINE_WAIT` · `CLEAN_LINE_DEFERRED` · `CLEAN_AT_HOME` · `CLEAN_YIELD`)이어야 한다. H4에는 운반 로봇을 기다리는 설계된
  기다림이 있어서 청소 장면의 f를 그대로 쓰면 정상 동작에도 걸리기 때문이다(12-13 판 README 1.4). **청소 장면 f보다 좁다.**
- 만남이 없으면 만남 항목은 해당 없음(지킴)으로 센다. 시간 항목(O_IN 앞 합 274.5 s)은 기록만 한다.

### 1.6 판과 합격

- 판정 판 6판, 차례 s1b 1, s2 1, s1b 2, s2 2, s3 1, H4 1(사용자 지시: s1b 2판, s2 2판, s3 1판, H4 1판). 판 폴더
  `~/gz_runs/cs1213/`, 묶음 기록 `~/gz_runs/cs1213_batch.log`, 실행 `bash run_skip_batch.sh cs1213 <real|disc>`.
- **6판이 모두 합격해야 A3 합격**이다. 그러면 A4(release에 넣고 켜기)로 간다.
- 불합격(끝 코드 4)은 기록하고 다음 판으로 간다(사용자 12-13 18:30: "불합격은 기록하고 다음 일은 계속 돈다").
- 멈춤(사용자: "멈추는 경우는 같은 도구 · 안전 실패가 두 번일 때뿐이다"): 실패를 종류별로 세어, **같은 종류가 묶음에서 두 번째일
  때만** 멈춘다. 첫 번째면 그 판 폴더를 옮기고(`<판>_failN` · `<판>_invN`) 같은 판을 다시 돈다. 종류는 다음과 같다.
  - 도구: 판정기 `tool_error`, 청소 장면 판정 모드가 skip이 아님, 실행기 끝 코드 1 · 2(끝 코드마다 따로: 설정 · precheck · 잠금 ·
    사용법), AMCL z_hit · z_rand가 실물 값과 다름.
  - 안전: MEMSTOP, 벽시계 상한으로 끊김(종류 둘). 이 판은 판정과 상관없이 무효로 다룬다(H4 판정기는 벽시계 상한을 보지 않는다).
  - 무효(끝 코드 5)의 까닭: 실시간 비, 판 끝 기록 없음, 물체 자세, AMCL 값 못 읽음, 판정 못 함, 그 밖(종류 여섯).
  - 예외 하나: 묶음 시작 전 설치본 확인(1.2절 기능 수치, 1.1절 시뮬 AMCL 기본)이 틀리면 바로 멈춘다. 다시 해도 같은 결과이고, 그
    설치본으로 돈 판은 이 기준의 판이 아니기 때문이다.
  - 이미 판정된 판 폴더는 이 묶음 설정(같은 바퀴 `wheel_shape:=`, 청소 장면은 판정 모드 skip, AMCL 일치)일 때만 다시 쓰고, 아니면
    `<판>_staleN`으로 옮기고 다시 돈다.
- Gazebo 칸 1 순서(모든 창 같음): 창 3 실물 폭 바퀴 확인 → 창 1 A3 → 창 3 Smac 2D 정식 판 → 창 1 B3 → 창 3 라티스 → 창 2 마지막
  H4. 앞 차례가 준비되지 않았으면 다음 차례가 먼저 쓴다. 실행기가 판마다 무거운 작업 잠금(`~/ros2camp/.heavy_run.lock`)을 쥐고
  놓는다. 칸을 쥘 때와 놓을 때 창 2 · 3에 알린다.

### 1.7 느슨해진 기준 (지난 판과 견줘)

- c(같은 줄 이어 닦기)를 판정에서 뺐다(사용자 A2 지시: "기록만 한다"). 기본 띠에서는 돌아가는 다리가 대부분 거절되어 줄을
  건너뛰므로 c를 판정하면 기능이 의도대로 움직여도 불합격이 된다.
- d를 세 장면 모두 같은 `d_gaps_retried`로 본다. 12-13 d는 S3에서 건너뛴 구간이 줄 끝까지 닿고 다시 시도 뒤 `CLEAN_SKIPPED`가
  정확히 하나여야 했다. 이번에는 다시 시도한 구간이 닦이면 SKIPPED가 없어도 되고, S3의 줄 끝 조건도 보지 않는다(사용자 A2 문구는
  "건너뛴 구간은 바퀴 끝에 다시 시도"뿐이다). 옛 d는 `record.d_old`에 남긴다. 대신 다시 시도 줄을 실제로 보냈는지는 새로 본다(조임).
- H4의 청소 로봇 f는 "알리지 않은 섬 0"이다(1.5절). 기다림을 알린 사건 뒤에 10 s 넘게 선 것은 세지 않으므로, 사용자 A2 문구("사건
  없이 10 s 넘게 선 일 0")보다 좁다. 12-13 판부터 쓰던 H4 정의이고, 까닭은 1.5절에 적었다.

## 2. 판 도구 바뀐 것 (`../clean_avoid/`, 7b90bfe99와 그 뒤 Codex 고침)

- `ca_judge.py --mode skip`(또는 환경 `CA_JUDGE_MODE=skip`): 1.4절. 출력 JSON에 `mode`가 있다. 시험 `test_ca_judge.py`에 건너뛰기
  모드 시험(거절된 다리 → GAP → RETRY → 다시 시도 줄 보냄 → SKIPPED 합격, RETRY 0 · 2번 · SKIPPED 2번 · SKIPPED가 RETRY 앞 ·
  다시 시도 줄을 보내지 않음 · 계획 줄만 보냄 · RETRY 앞에 보냄이면 d 불합격, 문구를 못 읽으면 불합격, 돌아간 판은 c를 기록만,
  a · b · g 그대로, s3도 같은 d이고 옛 d는 기록만, 모르는 모드 거절과 환경 변수) 포함 91개 통과.
- `ca_lib.sh` `wheel_arg`, `run_ca.sh` · `run_h4_ca.sh`: 환경 `CA_WHEEL=real|disc|sphere`면 `wheel_shape:=<값>`을 launch 인자에
  붙이고, 설치본 `gz.launch.py`가 그 인자를 선언하는지 본다(선언하지 않은 인자는 ros2 launch가 말없이 버린다).
- `run_skip_batch.sh`: 1.6절 묶음.

## 3. 판정 판 결과

(판이 끝나면 적는다.)
