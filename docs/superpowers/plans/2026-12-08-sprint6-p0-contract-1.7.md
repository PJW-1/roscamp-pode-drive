# 스프린트 6 P0 contract 1.7 · 원본 기록 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** contract 1.7에 관리 명령 `/fleet/abort_trip` · `/fleet/manual_ship`과 새 사건 코드 넷을 올리고, fleet이 `abort_trip`을 열게 합니다. 명세 · 통신 규칙 · 원본 결정 기록도 같은 브랜치에서 맞춥니다.

**Architecture:** 메시지 형은 바꾸지 않습니다(`TripCommand` · `RobotCommand` 그대로). `contract.yaml`에 이름 둘과 `reason_codes.event` 분류를 더합니다. fleet 노드는 `TRIP_COMMANDS`에 이름 한 줄만 더합니다. 주문 코어가 처리하기 전까지 `abort_trip`은 지금의 `NOT_IMPLEMENTED` 답을 그대로 냅니다. 명령 처리 코드는 줄 B(C-04) · 줄 C(C-05)의 몫입니다.

**Tech Stack:** ROS 2 Jazzy, `fleet_interfaces`(contract.yaml), Python 3 · pytest, colcon

**Spec:** `docs/superpowers/specs/2026-12-08-sprint6-p0-contract-1.7-design.md` (승인 2026-12-08, 3-5 안 1)

## Global Constraints

- 작업 위치: worktree `/home/ane/dev_ws/roscamp-repo-2/.claude/worktrees/sprint6-order-manage`, 브랜치 `feat/sprint6-order-manage`(기준 `origin/dev` `2cfa08f`).
- 커밋 메시지는 Conventional Commits, 한국어 설명, 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 인터페이스를 바꾸는 커밋에서 `contract.yaml` · 명세 · 통신 규칙을 함께 고칩니다(CLAUDE.md 공통 규칙). 그래서 Task 1과 Task 3은 한 커밋입니다.
- 새 이름: 키 `abort_trip` → `/fleet/abort_trip`(`fleet_interfaces/srv/TripCommand`), 키 `manual_ship` → `/fleet/manual_ship`(`fleet_interfaces/srv/RobotCommand`). 둘 다 `not_in_fake: true`.
- 새 사건 코드: `MANUAL_SHIP_DONE`(INFO), `MODE_SWITCHED`(INFO), `MODE_SWITCH_INCOMPLETE`(WARN), `RECOGNITION_SHORT`(WARN). contract에서는 `reason_codes.event`에 둡니다.
- 바꾸지 않는 것: `.srv` · `.msg`, DB(`admin_action` CHECK), 브리지 `COMMANDS`, 명세 3.1 "지금 받는 명령" 칸, SB-03.
- 문서는 한국어로 씁니다. 사용자 이름은 쓰지 않고 "주문·운영 관제 담당"으로 씁니다.
- DB 비밀번호 파일(`~/.pgpass`, `design/db/secrets/`)은 열지 않습니다.
- 커밋 전 훅(`.claude/hooks/precommit-review.sh`)이 결정 · 규격 경로(`interfaces/fleet_interfaces/*`, `docs/설계/*`, `docs/superpowers/*`, fleet 코드)에 decision-scout · spec-reviewer 검토를 요구합니다. 훅이 요구하면 검토를 돌리고, 지적이 나오면 고친 뒤 커밋합니다.
- push · PR은 사용자가 요청할 때만 합니다.

## Review Focus

- **설치된 contract가 옛 판인 채 fleet 노드를 켬:** `TRIP_COMMANDS`의 `abort_trip`을 찾지 못해 노드가 켜지지 않습니다. 이것은 예상된 동작(IR-05, 모르는 키는 오류)입니다. 판 번호를 알릴 때 "`fleet_interfaces`를 다시 빌드"를 함께 적습니다(Task 4).
- **주문 코어 처리 전에 `/fleet/abort_trip`을 부름:** 거절 `NOT_IMPLEMENTED`로 한 번만 답하고, `ReportCommand`도 `REJECTED` 한 번만 남아야 합니다. Task 2 시험이 고정합니다.
- **real 모드 대조(`check_interfaces.py --mode real`):** RQ-F8 전까지 `/fleet/manual_ship`이 없다고 나옵니다. 예상된 것이므로 알림에 적습니다(Task 4). fake 모드는 `not_in_fake`라 건너뜁니다. Task 1 시험이 고정합니다.
- **사유 코드를 한 묶음으로 펴서 쓰는 곳**(`fleet_manager/admin.py` `Codes`): `event` 분류가 더해져도 이름만 늘어납니다. 기존 거절 코드 조회는 그대로여야 합니다. 기존 `test_admin.py` · `test_node_admin.py` 통과로 확인합니다.
- **`abort_trip`에 `mark_missing`을 실어 보냄:** 명세에 "비움"이라고 적는 것으로 그칩니다. 처리 쪽 검사는 줄 B 몫이라 이 계획의 시험은 없습니다.

---

### Task 0: 지금까지의 문서 정리를 먼저 커밋

이미 고쳐 둔 문서(마감 설계 9장, 로드맵 v0.6, 개발 요청 U-02 (B) 반영, P0 설계, `.gitignore`)를 코드 작업과 나눠 먼저 커밋합니다.

**Files:**
- Modify (이미 고침): `.gitignore`, `docs/superpowers/specs/2026-12-03-sprint5-closing-design.md`, `reports/스프린트_6회차/주문-운영-로드맵.md`, `reports/스프린트_6회차/개발요청_fleet_시험모드_재시작복구_2026-12-07_사람용.md`, `…_AI용.md`, `reports/스프린트_6회차/개발요청_Phody_시험모드_2026-12-07_사람용.md`
- Create (이미 씀): `docs/superpowers/specs/2026-12-08-sprint6-p0-contract-1.7-design.md`, 이 계획 파일

- [ ] **Step 1: 바뀐 파일이 위 목록과 같은지 확인**

Run: `git status --short`
Expected: 위 파일만 나옴(`M` 여섯, `??` 둘)

- [ ] **Step 2: 커밋**

```bash
git add .gitignore docs/superpowers/specs/2026-12-03-sprint5-closing-design.md \
  docs/superpowers/specs/2026-12-08-sprint6-p0-contract-1.7-design.md \
  docs/superpowers/plans/2026-12-08-sprint6-p0-contract-1.7.md reports/스프린트_6회차/
git commit -m "docs(sprint6): 마감 앞당김(9장) · 로드맵 v0.6 · P0 contract 1.7 설계와 계획

U-10 정함(마감 구현은 다음 회차, C-15에서 함께 쓸 것을 앞당김),
U-02 구분은 따로 명령 /fleet/abort_trip(B), .gitignore 주석 정리

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 1: contract 1.7 (이름 둘 · 사건 코드)

**Files:**
- Modify: `interfaces/fleet_interfaces/contract.yaml` (`version`, 변경 이력, `reason_codes`, 구간 C 관리 명령 목록 `:116-125` 부근)
- Test: `pc/fleet_core/test/test_contract.py`

**Interfaces:**
- Produces: 계약 키 `abort_trip` · `manual_ship`, `contract.reason_codes["event"]`. Task 2의 fleet 노드가 `contract.name("abort_trip")`을 씁니다.

- [ ] **Step 1: 실패하는 시험으로 고침**

`test_contract.py`에서:
- `test_the_contract_is_version_1_6`의 이름과 값을 `test_the_contract_is_version_1_7`, `== 1.7`로 바꿉니다.
- `SPEC_NAMES`에 두 줄을 더합니다: `"abort_trip": ("/fleet/abort_trip", "srv/TripCommand")`, `"manual_ship": ("/fleet/manual_ship", "srv/RobotCommand")`.
- `test_reason_code_table_has_the_spec_codes`의 `len(codes) == 36`을 `40`으로 바꿉니다.
- 새 시험을 더합니다.

```python
# ---- 계약 1.7: 개발자 강제 종료 · 수동 출고 완료 명령, 사건 코드 ----
def test_contract_1_7_adds_two_admin_commands_left_out_of_the_fake_check(contract):
    fake = {e.name for e in contract.expanded(include_real_only=False)}
    real = {e.name for e in contract.expanded(include_real_only=True)}
    for name in ("/fleet/abort_trip", "/fleet/manual_ship"):
        assert name in real and name not in fake


def test_contract_1_7_lists_the_new_event_codes(contract):
    assert contract.reason_codes["event"] == [
        "MANUAL_SHIP_DONE", "MODE_SWITCHED", "MODE_SWITCH_INCOMPLETE", "RECOGNITION_SHORT"]
```

- [ ] **Step 2: 실패 확인**

Run: `PYTHONPATH=pc/fleet_core python -m pytest pc/fleet_core/test/test_contract.py -q`
Expected: FAIL. 판 1.6 ≠ 1.7, `abort_trip` · `manual_ship` 키 없음, `event` 키 없음, 36 ≠ 40.

- [ ] **Step 3: `contract.yaml` 고침**

- `version: 1.7`로 바꿉니다.
- 변경 이력 맨 위에 다음 줄을 넣습니다: `# 1.7 (2026-12-08): 브리지 ↔ fleet(C) 관리 명령 /fleet/abort_trip(TripCommand, 개발자 강제 종료, U-02) · /fleet/manual_ship(RobotCommand, 수동 출고 완료, Q-11 · RQ-F8), 사유 코드 표에 event(사건 코드 넷) — 형 변경 없음, fleet_interfaces만 다시 빌드`
- `reason_codes`의 `robot_state` 다음에 한 줄을 넣습니다: `event: [MANUAL_SHIP_DONE, MODE_SWITCHED, MODE_SWITCH_INCOMPLETE, RECOGNITION_SHORT]  # FleetEvent · ReportEvent code(새로 정한 것만, 기존 fleet 사건 코드는 C-09a)`
- `requeue_trip` 줄 다음에 `{key: abort_trip, name: "/fleet/abort_trip", type: fleet_interfaces/srv/TripCommand, not_in_fake: true}`를 넣습니다.
- `charge_end`(`/fleet/charge_end`) 줄 다음에 `{key: manual_ship, name: "/fleet/manual_ship", type: fleet_interfaces/srv/RobotCommand, not_in_fake: true}`를 넣습니다.

- [ ] **Step 4: 통과 확인**

Run: `PYTHONPATH=pc/fleet_core python -m pytest pc/fleet_core/test -q`
Expected: PASS (fleet_core 전체)

커밋은 Task 3과 함께 합니다(인터페이스와 명세를 같은 커밋에).

---

### Task 2: fleet 노드가 `/fleet/abort_trip`을 엶 (박정욱 님 리뷰 대상)

**Files:**
- Modify: `pc/fleet_manager/fleet_manager/fleet_manager_node.py:110` (`TRIP_COMMANDS`)
- Test: `pc/fleet_manager/test/test_node_admin.py` (`test_trip_commands_report_once_and_unknown_ones_are_not_implemented`)

**Interfaces:**
- Consumes: Task 1의 계약 키 `abort_trip`(설치된 `fleet_interfaces` share의 `contract.yaml`)
- Produces: 서비스 `/fleet/abort_trip`. 줄 B가 주문 코어 `on_trip_command`에서 `command == "abort_trip"`을 처리합니다.

- [ ] **Step 1: worktree 전용 colcon 작업 공간을 만들고 빌드**

메인 작업 공간(`$IPONIC_WS`)은 메인 트리를 가리키므로 쓰지 않습니다.

```bash
WS=/tmp/claude-1000/s/559069494768/scratchpad/p0_ws
mkdir -p $WS/src && ln -sfn /home/ane/dev_ws/roscamp-repo-2/.claude/worktrees/sprint6-order-manage $WS/src/repo
cd $WS && colcon build --symlink-install --packages-up-to fleet_manager
```

Expected: `Summary: N packages finished`, 실패 0

- [ ] **Step 2: 실패하는 시험 더함**

`test_trip_commands_report_once_and_unknown_ones_are_not_implemented`의 마지막 `for key in (...)` 묶음에 `"abort_trip"`을 더합니다. 그 아래에 한 번만 보고하는지 단언을 더합니다.

```python
    for key in ("return_to_shelf", "resume_held", "requeue_trip", "abort_trip"):
        assert call(graph, TripCommand, key, request_id=f"T-{key}", trip_id="O-1").reason == \
            "NOT_IMPLEMENTED"
    # 개발자 강제 종료는 주문 코어가 받기 전까지 미구현으로 한 번만 보고한다(U-02, 줄 B에서 받음)
    assert results(graph, "T-abort_trip") == ["REJECTED"]
```

- [ ] **Step 3: 실패 확인**

Run: `cd $WS && source install/setup.bash && cd src/repo && python -m pytest pc/fleet_manager/test/test_node_admin.py -q -k trip_commands`
Expected: FAIL. 서비스 `/fleet/abort_trip`이 없어 `call`이 기다리다 끝남.

- [ ] **Step 4: `TRIP_COMMANDS`에 `"abort_trip"`을 더함** (`requeue_trip` 뒤)

- [ ] **Step 5: 통과 확인**

Run: 같은 명령
Expected: PASS

- [ ] **Step 6: fleet_manager 전체 시험**

Run: `python -m pytest pc/fleet_manager/test -q`
Expected: PASS (기존 실패가 있으면 `dev` `2cfa08f`에서도 같은지 비교해 기록)

커밋은 Task 3 다음에 따로 합니다(박정욱 님이 한 줄만 리뷰하게).

---

### Task 3: 명세 · 통신 규칙 · 원본 결정 기록 (Task 1과 한 커밋)

**Files:**
- Modify: `docs/설계/인터페이스_명세.md` (머리 `:1-3`, 2.2 표 `:75-93`, 3.3 구간 C 표 `:160-191`, 4.4 머리 주석 `:429` · `:438`, 변경 이력)
- Modify: `docs/설계/통신_규칙.md` (변경 이력 한 줄)
- Modify: `docs/설계/설계_검토_사항.md` (목록 표 Q-11 `:26` · Q-27 `:42`, 본문 `### Q-11` `:121` · `### Q-27` `:322`, Q-04)
- Modify: `docs/설계/백엔드_검토_목록.md` (Q-11 `:243` · `:319`, Q-27 줄)

- [ ] **Step 1: 명세 v0.11**

3.3 표의 칸은 `| 이름 | 형 | 뜻(버튼) | 대상 | 신규 | 근거 |`입니다. 새 두 줄의 근거 칸은 `U-02` · `Q-11 · RQ-F8`입니다.

- 머리: `# 인터페이스 명세 (v0.11)`, 수정 날짜 2026-12-08, "contract 0.9 ~ 1.7".
- 2.2 표 맨 아래에 줄을 더합니다: `| 사건 코드 (`FleetEvent` · `ReportEvent`의 `code`, 1.7에서 정한 것) | `MANUAL_SHIP_DONE`(INFO, 수동 출고 완료로 Pode를 풂, 완료 때 한 번) · `MODE_SWITCHED`(INFO, 모드 전환 리셋 끝, `detail="mode=… epoch=… open_trips=… offline=…"`) · `MODE_SWITCH_INCOMPLETE`(WARN, 리셋을 끝내지 못함) · `RECOGNITION_SHORT`(WARN, 이번 촬영의 모자란 수, `detail`에 종류별 필요 · 모자람, U-13) |`
- 표 아래 "이 문서에서 붙인 이름" 문단에 `RECOGNITION_SHORT`(1.7)를 더합니다.
- 3.3 구간 C 표에 두 줄을 넣습니다(기존 `force_partial` · `charge_end` 줄과 같은 모양). 뜻은 다음과 같습니다.
  - `/fleet/abort_trip`: 개발자 강제 종료(`abort_trip.py`), 대상 운반 건. 0개면 취소(`OPERATOR_ABORT`), 1개 이상이면 `force_partial`과 같음.
  - `/fleet/manual_ship`: [수동 출고 완료], 대상 출고 쪽 Pode. 거절 `NOT_READY` · `ORDER_STATE`.
- 4.4 `TripCommand` 머리 주석 목록에 `abort_trip`을, `RobotCommand` 목록에 `manual_ship`을 더합니다. `TripCommand` 아래 주석 두 줄을 넣습니다.
  - `# abort_trip = 개발자 강제 종료: mark_missing은 비움. 0개면 CANCELLED(OPERATOR_ABORT), 1개 이상이면 force_partial과 같음`
  - `# force_partial 등 관리자 버튼의 0개는 취소하지 않고 재배정 대기(U-02, 2026-12-08)`
- 변경 이력에 v0.11 줄을 넣습니다(contract 1.7: 관리 명령 둘 · 사건 코드 넷).

- [ ] **Step 2: 통신 규칙 변경 이력 한 줄**

표 맨 위(가장 새 줄 자리)에 `| 2026-12-08 | (지금 판 + 0.1) | contract 1.7: 관리 명령 abort_trip · manual_ship과 사건 코드 넷. 새 규칙 없음(IR-20 · IR-21 그대로) |`를 넣고 문서 머리의 판도 같이 올립니다.

- [ ] **Step 3: 설계 검토 사항**

- **Q-11:** 목록 상태를 `결정 (2026-12-07)`으로 바꿉니다. 본문 상태 줄도 같게 하고, "결정:" 줄을 더합니다. 내용은 다음과 같습니다.
  - 지금 코드 그대로 둡니다. 출고를 기다리는 건은 보류하지 않습니다.
  - 교환 실패 · 출고 팔 장애는 관리자 [수동 출고 완료](`/fleet/manual_ship`, contract 1.7)로 끝냅니다.
  - 근거: fleet 개발 요청 F-15 · RQ-F8.
- **Q-27:** 목록 상태를 `결정 (2026-12-05) → 바꿈 (2026-12-07 H-6 · 2026-12-08 U-02)`로 바꿉니다. 본문에 "바뀐 결정:" 줄을 더합니다. 내용은 다음과 같습니다.
  - 관리자 버튼(팔 장애 보류 `force_partial`, 담는 중 보류 강제 출고, 팔 상태 모름 `force_partial`)의 0개는 재배정 대기(FILLING_PAUSE, 로봇 연결 비움)로 둡니다. 관리자가 바구니 빔 · 쥔 상품 정리를 확인합니다.
  - 개발자 강제 종료(`/fleet/abort_trip`)의 0개만 취소(`OPERATOR_ABORT`)합니다.
  - 옛 결정 글은 지우지 않고 남깁니다.
- **Q-04:** 상태는 열림 그대로 둡니다. "토의: fleet 개발 요청 F-14(2026-12-08 판)" 한 줄을 더합니다.

- [ ] **Step 4: 백엔드 검토 목록**

Q-11 줄(`:243` · `:319`)과 Q-27 줄의 상태 칸을 Step 3과 같은 말로 바꿉니다. 이 문서는 목록이므로 원본(설계 검토 사항)을 가리키는 말만 씁니다.

- [ ] **Step 5: 확인**

Run: `grep -n "abort_trip\|manual_ship\|RECOGNITION_SHORT" docs/설계/인터페이스_명세.md | wc -l`
Expected: 6 이상(3.3 두 줄, 4.4 머리 · 주석, 2.2)

Run: `grep -n "Q-11\|Q-27" docs/설계/설계_검토_사항.md docs/설계/백엔드_검토_목록.md | grep -c "열림"`
Expected: Q-11 · Q-27 줄에 "열림"이 남지 않음(다른 Q의 "열림"만 세지는지 눈으로 확인)

- [ ] **Step 6: Task 1 · 3 함께 커밋**

```bash
git add interfaces/fleet_interfaces/contract.yaml pc/fleet_core/test/test_contract.py \
  docs/설계/인터페이스_명세.md docs/설계/통신_규칙.md docs/설계/설계_검토_사항.md docs/설계/백엔드_검토_목록.md
git commit -m "feat(contract): 1.7 관리 명령 abort_trip · manual_ship과 사건 코드 넷

형 변경 없음(fleet_interfaces만 다시 빌드). 명세 v0.11, Q-11 결정 ·
Q-27 바뀐 결정(H-6 · U-02) 원본 기록

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

- [ ] **Step 7: Task 2 커밋**

```bash
git add pc/fleet_manager/fleet_manager/fleet_manager_node.py pc/fleet_manager/test/test_node_admin.py
git commit -m "feat(fleet): /fleet/abort_trip 서비스를 엶(처리는 주문 코어, 지금은 NOT_IMPLEMENTED)

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>"
```

---

### Task 4: 전체 확인과 알림 글

**Files:**
- Create: 없음 (알림 글은 사용자에게 답으로 드림)

- [ ] **Step 1: 영향 받는 시험 전체**

Run (빌드한 `$WS` 환경에서):
```bash
PYTHONPATH=pc/fleet_core python -m pytest pc/fleet_core/test -q
python -m pytest pc/fleet_manager/test pc/central/test -q
```
Expected: PASS. `pc/service_bridge/test`는 `IFP_PG_DSN`이 있을 때만 돌립니다. 없으면 돌리지 않았다고 보고합니다.

- [ ] **Step 2: 알림 글 초안을 답에 씀**

받는 사람은 세 담당입니다. 내용은 다음과 같습니다.
- contract 1.7 판 번호
- `fleet_interfaces`를 다시 빌드해야 함(옛 판이면 fleet 노드가 켜지지 않음)
- 박정욱 님께: `TRIP_COMMANDS` 한 줄 리뷰 부탁, `/fleet/manual_ship`은 RQ-F8에서 엶(그 전에는 real 대조에 "없음"으로 나옴)
- 새 사건 코드 넷

- [ ] **Step 3: 커밋 목록 확인**

Run: `git log --oneline origin/dev..HEAD`
Expected: 커밋 넷(sprint6 로드맵 · 문서 정리 · contract 1.7 · fleet 한 줄)
