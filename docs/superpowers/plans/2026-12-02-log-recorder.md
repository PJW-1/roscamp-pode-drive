# 로그 수집 서버 1차 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 설정 파일에 적은 토픽(펼친 뒤 최대 50개)을 관제 PC의 영속 볼륨 로그 DB(TimescaleDB)에 기록해, 12-04(금) 실물 시험 구간을 남긴다.

**Architecture:** 로그 DB는 운영 DB와 다른 compose(`design/logdb/`)에 이름 있는 볼륨으로 둔다. 기록 노드 `log_recorder`(ament_python, venv 파이썬으로 실행)가 contract에서 이름 · 타입 · QoS를 읽어 구독하고, 콜백은 JSON으로 바꿔 메모리 대기열에 넣기만 한다. 쓰기 스레드 하나가 0.5초 또는 500줄마다 묶어 `topic_log`에 쓰고, 끊김 · 버림 · 시작 · 멈춤은 `recorder_log`에 쓴다.

**Tech Stack:** ROS 2 Jazzy(rclpy, `rosidl_runtime_py`), `fleet_core.common.contract`, PostgreSQL 16 + TimescaleDB `timescale/timescaledb:2.32.2-pg16`, `psycopg` 3.3.9(venv `~/venv/iponic`), pytest, docker compose v2

**Spec:** `reports/로그_수집_서버/로그-수집-로드맵.md` v0.2 (근거: `docs/설계/로그_기록_서비스_기술_조사.md` v0.3, `docs/설계/통신_규칙.md` IR-01 · IR-31 · IR-55, `design/db/DB_접속_안내.md`)

## Global Constraints

- 브랜치: 이 worktree의 `claude/log-recorder-15d995`(기준 `dev` `ebde9de`). 주문·운영 로드맵 브랜치와 섞지 않는다. push · PR은 사용자가 한다.
- 문서 · 주석 · 커밋 메시지는 한국어. 커밋 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 토픽 이름 · 타입 · QoS는 contract에서 읽는다(IR-01). 코드에 contract 토픽 이름을 적지 않는다(contract 밖 `/rosout`만 설정 파일에 적음).
- 기록 노드는 운영 노드를 막지 않는다(IR-31): 콜백 안에서 DB · 파일 · 잠금 대기를 하지 않는다. 로그 DB 값으로 운영을 정하지 않는다(IR-55).
- 한도: 펼친 토픽 수 **최대 50**(`HARD_LIMIT = 50`). 넘거나 같은 토픽이 두 번이면 켜지지 않고 오류.
- 상태 토픽 여부는 설정 항목의 `state: true`로만 정한다. QoS(STATE)로 짐작하지 않는다.
- 상태 거르기: **값이 바뀔 때 + 1초마다 한 번.** `/rosout`은 `level >= 30`(WARN 이상)만.
- 묶어 쓰기: **0.5초 또는 500줄**마다.
- `heartbeat`는 기록하지 않는다(R-05).
- 로그 DB: 이미지 `timescale/timescaledb:2.32.2-pg16`, 볼륨 `ifp_logdb_data`, 포트 `127.0.0.1:55433`, DB 이름 `ifp_log`, compose 프로젝트 이름 `ifp_logdb`. 운영 DB(`design/db/compose.yaml`, 55432, tmpfs)는 건드리지 않는다.
- 계정: `log_owner`(NOLOGIN, 표 주인) · `log_writer`(INSERT만) · `log_reader`(SELECT만). 비밀번호는 compose secrets와 `~/.pgpass`로만, 소스 · SQL에 넣지 않는다(G1).
- 접속은 서비스 이름으로: 기록 노드 `IPONIC_LOGDB_DSN=service=ifp_log`, 시험 `IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin`. 기본 DSN을 코드에 두지 않는다.
- 실행은 서비스 브리지처럼 venv 파이썬 모듈 실행(`python -m log_recorder.main`), `ros2 run`으로 띄우지 않는다(개발 규칙 "가상환경").
- 지우기 · 압축은 넣지 않는다(R-08). 서비스 · 액션 기록, 인터페이스 변경, Grafana는 1차 밖.
- 하지 말 것: `reports/Integration Test Report Example.pdf` 커밋, Confluence 98315 수정, bare `git stash`, 남의 커밋하지 않은 변경 건드리기, 기능 목록 CSV 직접 수정.

## Review Focus

1. **메시지 값이 JSONB에 못 들어감**: `float` NaN · ±Inf(배터리 · 좌표 미정 값), 문자열 안의 `\x00`. 한 줄 때문에 500줄 묶음이 통째로 실패하면 안 된다. 기대: 변환 단계에서 NaN → `"NaN"`, `\x00` → `"�"`로 바꾸고(Task 3), 그래도 DB가 거절한 줄은 그 줄만 버리고 `recorder_log`에 `BAD_ROW`(Task 5).
2. **가짜 실행의 sim 시각**: `use_sim_clock`이면 `stamp`가 1970년대 값이다. 기대: 받은 시각과 1시간 넘게 다르거나 0이면 `ts`는 받은 시각, `ts_source='recv'`(Task 3).
3. **로그 DB가 처음부터 꺼져 있음**: 기록 노드를 DB보다 먼저 켜도 죽지 않고, 붙을 때까지 다시 시도하며 그 사이 끊긴 구간을 `GAP`으로 남긴다(Task 5).
4. **상태 메시지의 `stamp`만 바뀜**: 매 메시지가 "바뀜"으로 보이면 거르기가 무의미해진다. 기대: 비교할 때 이름이 `stamp`인 칸은 깊이와 상관없이 뺀다(Task 4).
5. **DB 멈춘 동안 사건이 쌓임**: 대기열 상한을 넘으면 오래된 것부터 버리고 토픽별 버린 수를 노드 로그와(복구 뒤) `recorder_log`에 남긴다. 메모리가 끝없이 늘면 안 된다(Task 4 · 5).

---

## 파일 구조

| 파일 | 책임 |
|---|---|
| `design/logdb/compose.yaml` | 로그 DB 컨테이너 · 볼륨 · secrets · 포트 |
| `design/logdb/log_db.sql` | 확장, 계정(있으면 건너뜀), 표 2개, hypertable, 권한. 몇 번 돌려도 같은 결과 |
| `design/logdb/initdb/20_passwords.sh` | 컨테이너 첫 시작 때 secrets에서 `log_writer` · `log_reader` 비밀번호를 걸어 줌 |
| `design/logdb/README.md` | 켜기 · 끄기 · 볼륨 지우기와 위험, 비밀번호 바꾸기, 시험 |
| `design/logdb/tests/conftest.py`, `test_log_db.py` | 스키마 · 권한 시험(관리자 DSN) |
| `tools/db/setup_logdb_secrets.sh` | 비밀번호 파일 3개, `~/.pgpass` 55433 줄, `~/.pg_service.conf` 섹션 3개 |
| `pc/log_recorder/log_recorder/config.py` | 설정 읽기 · contract로 펼치기 · 검사 (ROS 없음) |
| `pc/log_recorder/log_recorder/convert.py` | 메시지 → JSON 사전, 시각 고르기 |
| `pc/log_recorder/log_recorder/gate.py` | 상태 거르기, `/rosout` 수준 거르기 (ROS 없음) |
| `pc/log_recorder/log_recorder/buffer.py` | `Row`, 대기열(상태 최신 한 칸 · 사건 상한), 버린 수 (ROS 없음) |
| `pc/log_recorder/log_recorder/writer.py` | 쓰기 스레드: 묶어 쓰기, 다시 붙기, `recorder_log` (ROS 없음) |
| `pc/log_recorder/log_recorder/node.py` | rclpy 노드: 구독 만들기, 콜백 → 거르기 → 대기열, `system_mode` 따라가기 |
| `pc/log_recorder/log_recorder/main.py` | 진입점: 인자 · 환경 변수 · 노드와 쓰기 스레드 시작/멈춤 |
| `pc/log_recorder/config/topics.yaml` | 1차 기본 토픽 |
| `pc/log_recorder/README.md` | 실행 · 설정 칸 · 시험 명령 |
| `tools/logdb/queries/*.sql` | 시험 뒤 보는 질의 모음 |

---

### Task 1: 문서 반영 (1차 부분 결정)

코드 없음. 결정 기록만 한다. 인터페이스를 바꾸지 않으므로 `contract.yaml`은 고치지 않는다.

**Files:**
- Modify: `docs/설계/설계_검토_사항.md` (1장 표 Q-22 줄, 2장 Q-22 절, 변경 이력)
- Modify: `docs/설계/로그_기록_서비스_기술_조사.md` (머리 상태 줄, 4.8 제목, 7장 상태 칸, 변경 이력 → v0.4)
- Modify: `docs/설계/인터페이스_명세.md` 3.5 `/central/events` 줄
- Modify: `docs/설계/주문_흐름_1차_인터페이스.md` 3.3 "E 기록" 줄
- Modify: `docs/superpowers/specs/2026-11-18-order-db-design.md` 23 · 42 · 595 · 599행의 InfluxDB 문구
- Modify: `reports/로그_수집_서버/로그-수집-로드맵.md` (v0.3)

- [ ] **Step 1: Q-22에 "부분 결정 (2026-12-02, 1차)" 줄을 더한다.** 1장 표 상태 칸은 `열림 (1차 부분 결정 2026-12-02)`. 2장 Q-22에 R-01 ~ R-08을 한 줄씩(TimescaleDB pg16 · 관제 PC 별도 compose · 이름 있는 볼륨 · 계정 셋 · 표 둘 · 상태 토픽은 설정 `state: true` · heartbeat 뺌 · psql 질의 모음 · `system_mode` 칸 · 1차 지우지 않음), 남은 것(서비스 · 액션 · 화면 · 보관 기간 · Q-21의 2)을 적는다. 상태는 "열림"으로 둔다. Q-25 표 줄의 "로그 DB 계정은 Q-22와 함께"에 "(R-03, 2026-12-02)"를 덧붙인다.

- [ ] **Step 2: 조사 문서 7장 상태 칸을 아래대로 고친다.** 머리 상태 줄과 4.8 제목의 contract 표기는 "지금 1.3"으로.

| LG | 새 상태 | 근거 |
|---|---|---|
| LG-01 | 결정 (2026-12-02, 1차) | R-01 · R-02 |
| LG-02 | 결정 (2026-12-02, 1차 범위) | 로드맵 1장 |
| LG-04 | 부분 결정 (상태 거르기 · 큰 토픽 제외. 스냅샷 녹화는 제안) | R-04 |
| LG-05 | 결정 (2026-12-02) | R-07 |
| LG-06 | 보류 (1차는 지우지 않고 잼, R-08) | R-08 |
| LG-07 | 부분 결정 (1차 psql 질의 모음, Grafana는 제안) | R-06 |
| LG-10 | 결정 (2026-12-02, 1차 = 4.8의 1단계, heartbeat 제외) | 로드맵 1장 · R-05 |
| LG-03 · LG-08 · LG-09 | 제안 그대로 | — |

- [ ] **Step 3: 명세 3.5 · 주문 흐름 3.3 · 주문 DB 설계를 고친다.** `/central/events` 받는 쪽 = `log_recorder`(로그 DB 기록, 운영에 쓰지 않음 IR-55). 주문 DB 설계의 "InfluxDB"는 "로그 DB(TimescaleDB, Q-22 1차 결정 2026-12-02)"로. 명세 버전 줄은 올리지 않는다(인터페이스 변경 없음); 변경 이력 표가 있으면 한 줄 더한다.

- [ ] **Step 4: 로드맵을 v0.3으로.** 1장 표 제목을 "contract 1.3에서 펼친 수 14 + `/rosout` 1 = 15개"로 고치고 `heartbeat` 줄은 "R-05로 뺌"으로 표시한다(contract 1.3 토픽은 펼친 뒤 15개이고 그중 heartbeat 1개를 뺌, PR #31 병합 뒤 다시 셈). 0장 단계 0 상태를 "완료", 4장 표 각 줄에 이 계획 Task 번호를 적는다.

- [ ] **Step 5: 확인과 커밋**

Run: `git status --short && grep -n 'Q-22' docs/설계/설계_검토_사항.md | head -3`
Expected: 위 6개 파일만 보임(로드맵이 아직 커밋 전이면 `??`), Q-22 표 줄에 "1차 부분 결정".

```bash
git add docs/설계 docs/superpowers/specs/2026-11-18-order-db-design.md reports/로그_수집_서버/로그-수집-로드맵.md
git commit -m "docs: 로그 DB 1차 부분 결정(Q-22 · LG 상태 · 받는 쪽) 반영"
```

---

### Task 2: 로그 DB (compose · 스키마 · 계정 · 비밀번호)

**Files:**
- Create: `design/logdb/compose.yaml`, `design/logdb/log_db.sql`, `design/logdb/initdb/20_passwords.sh`, `design/logdb/README.md`
- Create: `design/logdb/tests/conftest.py`, `design/logdb/tests/test_log_db.py`
- Create: `tools/db/setup_logdb_secrets.sh`
- Modify: `.gitignore` (`design/logdb/secrets/` 한 줄)

**Interfaces:**
- Produces (다음 Task가 쓰는 스키마):

```sql
topic_log(ts timestamptz NOT NULL, ts_source text NOT NULL CHECK (ts_source IN ('header','stamp','recv')),
          recv_ts timestamptz NOT NULL, topic text NOT NULL, key text, type text NOT NULL,
          system_mode text NOT NULL CHECK (system_mode IN ('NORMAL','TEST','UNKNOWN')),
          run_id uuid NOT NULL, data jsonb NOT NULL)
  -- hypertable on ts, chunk 1 day. 인덱스 (topic, ts DESC)
recorder_log(ts timestamptz NOT NULL DEFAULT now(), run_id uuid NOT NULL,
             kind text NOT NULL CHECK (kind IN ('START','STOP','GAP','DROP','BAD_ROW')),
             since timestamptz, until timestamptz, dropped integer NOT NULL DEFAULT 0, detail jsonb)
  -- 보통 표. 인덱스 (ts)
```
- Produces: `~/.pg_service.conf` 섹션 `[ifp_log]`(log_writer, dbname ifp_log) · `[ifp_log_reader]`(log_reader, ifp_log) · `[ifp_log_admin]`(postgres, dbname postgres), 모두 `host=127.0.0.1 port=55433`.

- [ ] **Step 1: 시험 틀을 쓴다.** `design/logdb/tests/conftest.py`는 `design/db/tests/conftest.py`와 같은 방식: `IFP_LOGDB_ADMIN_DSN`이 없으면 안내를 찍고 `SystemExit(2)`. 함수 범위 고정물 `log_db`가 `lr_<uuid8>` DB를 만들고 `log_db.sql`을 적용한 뒤 그 DSN을 주고, 끝나면 `DROP DATABASE … WITH (FORCE)`.

- [ ] **Step 2: 실패하는 시험을 쓴다** (`test_log_db.py`)

```python
def test_tables_and_hypertable(log_db):
    # topic_log가 hypertable이고 recorder_log는 보통 표
    assert q(log_db, "SELECT count(*) FROM timescaledb_information.hypertables WHERE hypertable_name='topic_log'") == 1
    assert q(log_db, "SELECT count(*) FROM timescaledb_information.hypertables WHERE hypertable_name='recorder_log'") == 0

def test_owner_is_log_owner_nologin(log_db):
    assert q(log_db, "SELECT tableowner FROM pg_tables WHERE tablename='topic_log'") == "log_owner"
    assert q(log_db, "SELECT rolcanlogin FROM pg_roles WHERE rolname='log_owner'") is False

def test_writer_inserts_only(log_db):
    # SET ROLE log_writer로: INSERT 두 표 성공, SELECT · UPDATE · DELETE · TRUNCATE는 InsufficientPrivilege
def test_reader_selects_only(log_db):
    # SET ROLE log_reader로: SELECT 성공, INSERT는 InsufficientPrivilege
def test_checks_reject_bad_values(log_db):
    # ts_source='x', system_mode='RUN', kind='OTHER' → CheckViolation
def test_sql_is_rerunnable(log_db):
    # log_db.sql을 같은 DB에 한 번 더 적용해도 오류 없음
```

- [ ] **Step 3: 시험이 실패하는지 본다** (DB가 아직 없으므로 접속 오류 또는 안내 후 코드 2)

Run: `IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest design/logdb/tests -q`

- [ ] **Step 4: `tools/db/setup_logdb_secrets.sh`를 쓴다.** `setup_db_secrets.sh`를 본뜬다: `umask 077`, 폴더 `design/logdb/secrets/`(700), 파일 `postgres_password` · `log_writer_password` · `log_reader_password`(644, 영숫자 32자, 있으면 그 값을 씀), `~/.pgpass`에 `127.0.0.1:55433:*:<user>:<pw>` 세 줄(있으면 건너뜀, 다르면 값을 보이지 않고 멈춤), 서비스 섹션 셋(위 Interfaces). 끝에 다음 할 일(`docker compose -f design/logdb/compose.yaml up -d`, 환경 변수 두 개)을 찍는다. 운영 DB의 55432 줄 · `ifp_test*` 섹션은 읽지도 고치지도 않는다.

- [ ] **Step 5: `compose.yaml`을 쓴다.** 요점:

```yaml
name: ifp_logdb
services:
  db:
    image: timescale/timescaledb:2.32.2-pg16
    command: ["postgres", "-c", "timescaledb.telemetry_level=off"]
    environment: {POSTGRES_DB: ifp_log, POSTGRES_PASSWORD_FILE: /run/secrets/postgres_password, NO_TS_TUNE: "true"}
    secrets: [postgres_password, log_writer_password, log_reader_password]
    ports: ["127.0.0.1:55433:5432"]
    volumes:
      - ifp_logdb_data:/var/lib/postgresql/data
      - ./log_db.sql:/docker-entrypoint-initdb.d/10_log_db.sql:ro
      - ./initdb/20_passwords.sh:/docker-entrypoint-initdb.d/20_passwords.sh:ro
    restart: unless-stopped
volumes:
  ifp_logdb_data: {name: ifp_logdb_data}   # 프로젝트 이름이 앞에 붙지 않게
secrets: …각 ./secrets/<이름> 파일
```
`NO_TS_TUNE`는 관제 PC 메모리를 fleet · 운영 DB와 나누므로 자동 조정을 끈다(이미지 문서에서 변수 이름을 확인하고, 다르면 맞는 이름으로).

- [ ] **Step 6: `log_db.sql`을 쓴다.** 순서: `CREATE EXTENSION IF NOT EXISTS timescaledb` → 계정 셋을 `DO` 블록으로 없을 때만 `CREATE ROLE`(`log_owner NOLOGIN`, `log_writer NOLOGIN`, `log_reader NOLOGIN`; 로그인은 20_passwords.sh가 켬) → `SET ROLE` 없이 표를 만들고 `ALTER TABLE … OWNER TO log_owner` → `create_hypertable('topic_log', by_range('ts', INTERVAL '1 day'), if_not_exists => TRUE)` → `REVOKE ALL ON DATABASE <current_database()> FROM PUBLIC`(`DO` + `format`) 뒤 `GRANT CONNECT`를 writer · reader에, `GRANT USAGE ON SCHEMA public`, `GRANT INSERT` 두 표 → writer, `GRANT SELECT` 두 표 → reader. 모든 `CREATE`는 `IF NOT EXISTS`. 비밀번호는 넣지 않는다.

- [ ] **Step 7: `initdb/20_passwords.sh`를 쓴다.** `/run/secrets/log_writer_password` · `log_reader_password`를 읽어 `psql -v ON_ERROR_STOP=1 -v pw="$(cat …)" --dbname "$POSTGRES_DB"`에 표준 입력으로 `ALTER ROLE log_writer WITH LOGIN PASSWORD :'pw';`를 준다(`-c`는 변수를 펼치지 않으므로 쓰지 않음). 비밀번호를 찍지 않는다.

- [ ] **Step 8: DB를 띄우고 시험을 통과시킨다**

Run:
```bash
bash tools/db/setup_logdb_secrets.sh
docker compose -f design/logdb/compose.yaml up -d && sleep 10
IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest design/logdb/tests -q
psql service=ifp_log -c "INSERT INTO recorder_log(run_id, kind) VALUES (gen_random_uuid(), 'START')"
psql service=ifp_log -c "SELECT 1 FROM topic_log"      # permission denied 여야 함
psql service=ifp_log_reader -c "SELECT count(*) FROM recorder_log"
psql service=ifp_log_admin -d ifp_log -c '\dx'          # timescaledb 판, 압축 가능 여부(C-5)는 결과 절에 적음
```
Expected: pytest 전부 PASS, writer INSERT 성공 · SELECT 거절, reader 1줄 이상.

- [ ] **Step 9: 영속 확인(T-4 앞당김)**

Run: `docker compose -f design/logdb/compose.yaml down && docker compose -f design/logdb/compose.yaml up -d && sleep 5 && psql service=ifp_log_reader -c "SELECT count(*) FROM recorder_log"`
Expected: Step 8의 줄이 남아 있음. `docker volume ls | grep ifp_logdb_data` 한 줄.

- [ ] **Step 10: `design/logdb/README.md`를 쓴다.** 켜기 · 끄기, `down -v`와 `docker volume rm ifp_logdb_data`는 **기록을 모두 지운다**는 경고, 비밀번호 바꾸기(초기화 스크립트는 볼륨이 빌 때만 돌므로 `ALTER ROLE`을 관리자로 직접 돌리고 secrets · `~/.pgpass`를 같이 고침), 시험 명령, 다른 PC에서 볼 때는 SSH 터널(`DB_접속_안내.md` 6절 방식).

- [ ] **Step 11: 커밋**

```bash
git add design/logdb tools/db/setup_logdb_secrets.sh .gitignore
git commit -m "feat(logdb): 로그 DB compose · 스키마 · 계정 · 비밀번호 준비 스크립트"
```

---

### Task 3: 패키지 틀 · 설정 펼치기 · 메시지 변환

**Files:**
- Create: `pc/log_recorder/{package.xml,setup.py,setup.cfg,resource/log_recorder,log_recorder/__init__.py}`
- Create: `pc/log_recorder/log_recorder/config.py`, `pc/log_recorder/log_recorder/convert.py`
- Create: `pc/log_recorder/config/topics.yaml`
- Test: `pc/log_recorder/test/test_config.py`, `pc/log_recorder/test/test_convert.py`

**Interfaces:**
- Consumes: `fleet_core.common.contract.{Contract, QosSpec, load_contract}` (기존)
- Produces:

```python
# config.py
HARD_LIMIT = 50
ROSOUT_TYPE = "rcl_interfaces/msg/Log"
class ConfigError(ValueError): ...
@dataclass(frozen=True)
class TopicSpec:
    name: str; type: str; qos: QosSpec; key: str | None   # contract 밖이면 None
    state: bool; min_level: int | None                    # min_level은 ROSOUT_TYPE에만
def parse_config(data: dict, contract: Contract) -> list[TopicSpec]
def load_config(path: str | Path, contract: Contract) -> list[TopicSpec]

# convert.py
MAX_SKEW_NS = 3600 * 10**9
def to_jsonable(msg) -> dict                       # message_to_ordereddict + sanitize
def sanitize(value) -> object                      # 재귀: NaN/±Inf → "NaN"/"Infinity"/"-Infinity", str의 \x00 → �, bytes → hex 문자열, 배열 → list
def pick_ts(data: dict, recv_ns: int) -> tuple[int, str]   # (ns, 'header'|'stamp'|'recv')
```

설정 형식(이 칸 이름과 형식을 사용자가 상태 토픽을 더할 때 쓴다):

```yaml
max_topics: 50            # 생략하면 50. 50보다 크면 ConfigError
topics:
  - key: robot_state      # contract key → 이름 틀을 모두 펼침(/pode1/state …)
    state: true           # 상태 토픽: 바뀔 때 + 1초마다 한 번. 생략하면 false(받은 것 모두)
  - name: /rosout         # contract 밖: name · type · qos 모두 적음
    type: rcl_interfaces/msg/Log
    qos: {reliability: reliable, durability: volatile, depth: 100}   # 또는 contract 프로필 이름(EVENT 등)
    min_level: 30         # ROSOUT_TYPE에만 허용
```

1차 기본 `config/topics.yaml`(15개): `robot_state`(state) · `arm_state`(state) · `robots`(state, fleet가 5 Hz로 다시 발행) · `assignments` · `zones` · `order_board`(state, central이 1초마다 다시 발행) · `central_state`(state, 같은 이유) · `system_mode` · `close_state` · `events` · `/rosout`(min_level 30). `heartbeat`는 주석으로 "R-05로 뺌". 각 `state: true` 줄에 이유 주석.

- [ ] **Step 1: 패키지 틀을 만든다.** `pc/service_bridge`와 같은 모양: `setup.py`는 `packages=find_packages(exclude=['test'])`, `data_files`에 `share/log_recorder/config/topics.yaml`, `tests_require=['pytest']`, entry point `log_recorder = log_recorder.main:main`. `setup.cfg`의 `[build_scripts] executable = /usr/bin/env python3`. `package.xml` exec_depend: `rclpy` · `rosidl_runtime_py` · `rcl_interfaces` · `fleet_interfaces` · `fleet_core` · `ament_index_python`; test_depend `python3-pytest`.

- [ ] **Step 2: 실패하는 설정 시험을 쓴다** (`test_config.py`, 실제 `interfaces/fleet_interfaces/contract.yaml`을 `load_contract`로 읽음)

```python
def test_default_config_expands_to_15():
    specs = load_config(PKG / "config/topics.yaml", contract)
    assert len(specs) == 15
    assert {s.name for s in specs if s.key == "robot_state"} == {"/pode1/state", "/pode2/state", "/pode3/state"}
    assert "/fleet/heartbeat" not in {s.name for s in specs}
    assert next(s for s in specs if s.name == "/rosout").min_level == 30

def test_qos_comes_from_contract():
    s = spec_named("/central/events"); assert (s.qos.reliability, s.qos.depth) == ("reliable", 50)

def test_state_flag_from_yaml_not_qos():
    # robot_state에 state를 안 적으면 state=False (QoS가 STATE여도)
def test_over_50_rejected():      # 이름 직접 적은 토픽 51개 → ConfigError, 메시지에 "51" 과 "50"
def test_max_topics_above_hard_limit_rejected():  # max_topics: 60 → ConfigError
def test_lower_max_topics_applies():  # max_topics: 10 + 기본 15개 → ConfigError
def test_duplicate_topic_rejected():  # key: events + name: /central/events → ConfigError, 메시지에 토픽 이름
def test_unknown_key_rejected(); def test_service_key_rejected()   # key: report_trip(서비스) → ConfigError
def test_name_entry_needs_type_and_qos(); def test_name_with_placeholder_rejected()  # "/{pode}/x"
def test_min_level_only_for_log_type(); def test_unknown_field_rejected()   # 오타 칸(stat: true) → ConfigError
```

- [ ] **Step 3: 실패를 본다**

Run: `cd pc/log_recorder && ~/venv/iponic/bin/python -m pytest test/test_config.py -q`
Expected: FAIL (`ModuleNotFoundError: log_recorder.config`)

- [ ] **Step 4: `config.py`와 `config/topics.yaml`을 쓴다.** 펼치기는 `contract.expanded()`에서 `kind == "topic"`이고 key가 맞는 것만 고른다. 검사 순서: 칸 이름 → 항목 모양 → 펼치기 → 중복 → 한도. 오류 메시지는 한국어로, 어느 항목인지(번호 · key · name) 담는다.

- [ ] **Step 5: 통과를 본다** — 같은 명령, Expected: PASS

- [ ] **Step 6: 실패하는 변환 시험을 쓴다** (`test_convert.py`, ROS를 source한 셸에서. 실제 메시지 타입 사용)

```python
def test_robot_state_to_json():
    m = RobotState(robot_id="pode1", battery=0.5); d = to_jsonable(m)
    assert d["robot_id"] == "pode1" and d["pose"]["x"] == 0.0
    json.dumps(d, allow_nan=False)            # 그대로 JSON이 됨

def test_nan_and_inf_become_strings():
    d = to_jsonable(RobotState(battery=float("nan"), obstacle_x=float("inf")))
    assert d["battery"] == "NaN" and d["obstacle_x"] == "Infinity"

def test_nul_char_replaced():  assert to_jsonable(FleetEvent(detail="a\x00b"))["detail"] == "a�b"
def test_pick_ts_header():     # std_msgs/Header(stamp=t) → (t_ns, "header")
def test_pick_ts_stamp_field():# FleetEvent(stamp=t) → (t_ns, "stamp")
def test_pick_ts_zero_stamp_uses_recv():  # stamp 0 → (recv_ns, "recv")
def test_pick_ts_sim_time_uses_recv():    # stamp = 100 s(sim), recv = 지금 → (recv_ns, "recv")
def test_pick_ts_log_stamp():             # rcl_interfaces/msg/Log(stamp=t) → (t_ns, "stamp")
def test_pick_ts_no_stamp_uses_recv():    # std_msgs/msg/String → (recv_ns, "recv")
```
시각 순서는 `header.stamp` → 맨 위 `stamp` → 받은 시각. `|stamp - recv| > MAX_SKEW_NS`이거나 0이면 받은 시각.

- [ ] **Step 7: 실패를 보고, `convert.py`를 쓰고, 통과를 본다**

Run: `source /opt/ros/jazzy/setup.bash && source "$IPONIC_WS/install/setup.bash" && cd pc/log_recorder && ~/venv/iponic/bin/python -m pytest test/test_convert.py -q`
Expected: 처음 FAIL, 구현 뒤 PASS. `rosidl_runtime_py.convert.message_to_ordereddict`를 쓰고 타입마다 코드를 쓰지 않는다.

- [ ] **Step 8: 커밋**

```bash
git add pc/log_recorder
git commit -m "feat(log_recorder): 패키지 틀, 설정 펼치기(50개 한도 · 중복), 메시지 JSON 변환"
```

---

### Task 4: 거르기와 대기열

**Files:**
- Create: `pc/log_recorder/log_recorder/gate.py`, `pc/log_recorder/log_recorder/buffer.py`
- Test: `pc/log_recorder/test/test_gate.py`, `pc/log_recorder/test/test_buffer.py`

**Interfaces:**
- Produces:

```python
# gate.py
STATE_PERIOD_S = 1.0
def fingerprint(data: dict) -> str          # 깊이와 상관없이 "stamp" 키를 뺀 뒤 json.dumps(sort_keys=True)
class StateGate:
    def __init__(self, period_s: float = STATE_PERIOD_S): ...
    def admit(self, topic: str, data: dict, now_s: float) -> bool   # 바뀌었거나 마지막 저장 뒤 period_s 이상
def level_admit(data: dict, min_level: int) -> bool                 # data["level"] >= min_level

# buffer.py
EVENT_CAP = 20000
@dataclass(frozen=True)
class Row:
    ts_ns: int; ts_source: str; recv_ns: int; topic: str; key: str | None
    type: str; system_mode: str; data: dict
class RowBuffer:
    def __init__(self, event_cap: int = EVENT_CAP): ...
    def put_state(self, row: Row) -> None    # 토픽별 한 칸, 안 쓴 값을 덮으면 merged[topic] += 1
    def put_event(self, row: Row) -> None    # 상한 넘으면 가장 오래된 것을 버리고 dropped[topic] += 1
    def take(self, limit: int) -> list[Row]  # recv_ns 순으로 최대 limit개 꺼냄
    def pending(self) -> int
    def wait(self, timeout_s: float, min_rows: int) -> None   # pending >= min_rows 이거나 시간 끝까지 대기(쓰기 스레드용)
    def take_counts(self) -> tuple[dict[str, int], dict[str, int]]   # (dropped, merged)를 돌려주고 0으로
```
잠금은 `threading.Condition` 하나. `put_*`는 잠금을 잠깐만 잡고 기다리지 않는다(IR-31).

- [ ] **Step 1: 실패하는 시험을 쓴다**

```python
def test_gate_first_message_admitted()
def test_gate_same_value_within_period_rejected():   # t=0 저장, t=0.5 같은 값 → False
def test_gate_same_value_after_period_admitted():    # t=1.0 → True
def test_gate_changed_value_admitted_immediately():  # t=0.1 state 바뀜 → True
def test_gate_ignores_stamp_only_change():           # stamp만, 그리고 배열 안 원소의 stamp만 다름 → False
def test_gate_topics_independent()
def test_level_admit():  # 20 → False, 30 · 40 → True

def test_state_slot_keeps_latest_and_counts_merged()
def test_event_overflow_drops_oldest():   # cap 3에 5개 → take()가 3 · 4 · 5번, dropped == {"/central/events": 2}
def test_take_respects_limit_and_order():  # 상태 · 사건 섞어 recv_ns 순, limit 넘는 것은 남음
def test_take_counts_resets()
def test_wait_returns_early_when_min_rows():  # 다른 스레드가 put 하면 timeout 전에 돌아옴
```

- [ ] **Step 2: 실패를 본다** — `~/venv/iponic/bin/python -m pytest test/test_gate.py test/test_buffer.py -q` → FAIL(모듈 없음)
- [ ] **Step 3: `gate.py` · `buffer.py`를 쓴다**
- [ ] **Step 4: 통과를 본다** — 같은 명령 → PASS
- [ ] **Step 5: 커밋** — `git commit -m "feat(log_recorder): 상태 거르기 · rosout 수준 거르기 · 대기열"`

---

### Task 5: 쓰기 스레드 (묶어 쓰기 · 다시 붙기 · recorder_log)

**Files:**
- Create: `pc/log_recorder/log_recorder/writer.py`
- Test: `pc/log_recorder/test/test_writer_db.py`, `pc/log_recorder/test/conftest.py`

**Interfaces:**
- Consumes: `RowBuffer`, `Row` (Task 4), 스키마 (Task 2)
- Produces:

```python
FLUSH_S = 0.5; BATCH = 500; RETRY_S = (1.0, 2.0, 5.0)   # 다시 붙기 간격(마지막 값 반복)
class LogWriter(threading.Thread):
    def __init__(self, dsn: str, buffer: RowBuffer, run_id: uuid.UUID, *, config_summary: dict,
                 flush_s: float = FLUSH_S, batch: int = BATCH, retry_s=RETRY_S, log=logging.getLogger("log_recorder")): ...
    def run(self) -> None
    def stop(self, timeout_s: float = 2.0) -> None   # 남은 줄을 쓰고 STOP 한 줄, 시간 넘기면 포기
    @property
    def connected(self) -> bool
```
동작:
- 연결: `psycopg.connect(dsn, connect_timeout=2, autocommit=False, options="-c statement_timeout=5000")`. 처음 붙으면 `START`(detail = `config_summary`: 토픽 수 · 이름 목록 · state 토픽 목록).
- 한 바퀴: `buffer.wait(flush_s, batch)` → `take(batch)` → `executemany` INSERT `topic_log` → 커밋. `ts`/`recv_ts`는 ns → `datetime(tz=UTC)`, `data`는 `Jsonb`.
- `psycopg.OperationalError`(끊김): 꺼낸 묶음은 들고 있다가 다시 붙은 뒤 먼저 씀. 끊긴 동안 새로 꺼내지 않는다(대기열 정책이 넘침을 맡음). 처음 끊긴 시각을 기억, 노드 로그 WARN은 끊길 때 · 붙을 때 한 번씩만.
- 다시 붙으면: 들고 있던 묶음 → `GAP` 한 줄(`since`=끊긴 시각, `until`=붙은 시각, `dropped`=그동안 버린 수 합, `detail`={"dropped": 토픽별, "merged": 토픽별}).
- 붙어 있는데 버린 수가 생기면 10초에 한 번 `DROP` 한 줄 + 노드 로그 WARN(DB 밖 기록).
- 그 밖의 `psycopg.Error`(값 문제): 롤백 → 그 묶음을 한 줄씩 다시 넣고, 실패한 줄은 버리고 줄마다 `BAD_ROW`(detail = topic · 오류 문장 앞 200자). 같은 묶음을 끝없이 다시 시도하지 않는다.
- DB가 처음부터 없으면 `START`는 처음 붙을 때 쓰고, 그 전 구간은 `GAP`(since = 스레드 시작 시각)으로 남긴다.

- [ ] **Step 1: 시험 틀을 쓴다.** `conftest.py`: `IFP_LOGDB_ADMIN_DSN`이 없으면 DB 시험 파일만 건너뜀(`pytestmark = pytest.mark.skipif`), 있으면 Task 2와 같은 방식으로 새 DB에 `design/logdb/log_db.sql`을 적용하고 관리자 DSN(그 DB)을 준다. 쓰기는 관리자 DSN에 `options='-c role=log_writer'`를 붙여 권한도 같이 확인한다.

- [ ] **Step 2: 실패하는 시험을 쓴다**

```python
def test_start_row_and_batch_written(db):        # 3줄 넣고 1초 안에 topic_log 3줄, recorder_log START 1줄(detail에 토픽 수)
def test_batch_flushes_at_500_before_timer(db):  # flush_s=10, 500줄 넣음 → 2초 안에 500줄
def test_values_roundtrip(db):                   # ts_source · system_mode · key None · data jsonb 그대로, ts가 UTC로 맞음
def test_reconnect_after_backend_killed(db):     # 쓰는 중 pg_terminate_backend(그 연결) → 이후 넣은 줄도 쓰이고 GAP 1줄(since < until)
def test_starts_without_db_then_connects(admin):  # 아직 없는 DB 이름의 dsn으로 시작 → 예외 없이 connected False, 줄 2개 넣음
                                                  # → 그 DB를 만들고 log_db.sql 적용 → 10초 안에 START 1줄 · GAP 1줄(since = 시작 시각 근처) · topic_log 2줄
def test_stop_without_db_returns(admin):          # 닿지 않는 dsn으로 시작 → stop()이 3초 안에 끝남
def test_bad_row_skipped_not_batch(db):          # data에 NaN 남긴 Row(가공 안 함) 1줄 + 정상 4줄 → topic_log 4줄, BAD_ROW 1줄
def test_drop_row_written(db):                   # event_cap 2인 버퍼에 5개(끊김 없이) → DROP 줄의 dropped == 3
def test_stop_flushes_and_writes_stop(db)
```
`admin` 고정물은 관리자 DSN과 DB를 만들 수 있는 연결을 준다(`db` 고정물이 쓰는 것과 같은 도우미). 컨테이너를 실제로 멈췄다 켜는 확인은 Task 7의 T-3.

- [ ] **Step 3: 실패를 본다**

Run: `IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest pc/log_recorder/test/test_writer_db.py -q`
Expected: FAIL(모듈 없음)

- [ ] **Step 4: `writer.py`를 쓴다**
- [ ] **Step 5: 통과를 본다** — 같은 명령 → PASS. 환경 변수 없이 돌리면 이 파일만 skip되는지도 본다.
- [ ] **Step 6: 커밋** — `git commit -m "feat(log_recorder): 묶어 쓰기 스레드, 다시 붙기 · 끊긴 구간 · 버린 수 기록"`

---

### Task 6: 노드와 실행

**Files:**
- Create: `pc/log_recorder/log_recorder/node.py`, `pc/log_recorder/log_recorder/main.py`, `pc/log_recorder/README.md`
- Modify: `docs/개발_규칙.md` (가상환경 실행 표에 기록 노드 · 로그 DB 줄), `CLAUDE.md` · `AGENTS.md` (안내판 줄 하나: "로그 DB · 기록 노드 실행 → `design/logdb/README.md`, `pc/log_recorder/README.md`")
- Test: `pc/log_recorder/test/test_node.py`

**Interfaces:**
- Consumes: `TopicSpec`, `load_config` (Task 3), `to_jsonable`, `pick_ts` (Task 3), `StateGate`, `level_admit`, `RowBuffer`, `Row` (Task 4), `LogWriter` (Task 5), `to_ros_qos` (기존)
- Produces:

```python
# node.py
class LogRecorderNode(Node):
    def __init__(self, specs: list[TopicSpec], buffer: RowBuffer, mode_topic: TopicSpec): ...
    @property
    def system_mode(self) -> str            # 'NORMAL' | 'TEST' | 'UNKNOWN'
# main.py
def main(argv: list[str] | None = None) -> int
```
- 구독: `rosidl_runtime_py.utilities.get_message(spec.type)`, `to_ros_qos(spec.qos)`. 콜백 하나(스펙을 묶은 클로저): `recv_ns = time.time_ns()`(벽시계. sim 시각 아님) → `to_jsonable` → 수준 거르기(min_level) → `pick_ts` → state면 `StateGate.admit`(now = `time.monotonic()`) 통과 시 `put_state`, 아니면 `put_event`.
- `system_mode`: `mode_topic`(contract `system_mode`)을 늘 구독한다. 설정에 그 토픽이 있으면 같은 구독에서 기록도 하고(구독 하나), 없으면 따라가기만 하고 기록하지 않는다(한도에 세지 않음). 값이 `NORMAL` · `TEST`가 아니면 `UNKNOWN`. 행의 `system_mode`는 그 메시지를 받은 순간의 값.
- `main`: `rclpy.utilities.remove_ros_args` 뒤 argparse `--config`(기본 `share/log_recorder/config/topics.yaml`), `--contract`(기본 `fleet_interfaces` share의 `contract.yaml`). `IPONIC_LOGDB_DSN`이 없으면 안내 문장과 함께 종료 코드 2. 설정 오류(`ConfigError`)는 **rclpy를 켜기 전에** 이유를 stderr로 찍고 종료 코드 2(T-5). `run_id = uuid4()`. `SingleThreadedExecutor`로 spin, Ctrl-C · SIGTERM이면 `writer.stop()` 후 끝. 켤 때 노드 로그에 토픽 수 · run_id.

- [ ] **Step 1: 실패하는 시험을 쓴다** (rclpy, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, 시험마다 개인 도메인. DB 없음: 버퍼만 봄)

```python
def test_records_event_topic():          # /central/events에 FleetEvent 3개 발행 → buffer.take 3줄, key="events", ts_source="stamp"
def test_state_topic_filtered():         # /pode1/state 같은 값 0.1초 간격 10번 → 1~2줄
def test_system_mode_applied():          # SystemMode(mode="TEST") 발행(LATCHED) 뒤 사건 → 행 system_mode=="TEST"; 받기 전 행은 "UNKNOWN"
def test_mode_followed_without_recording():  # 설정에 system_mode 없음 → /system/mode 행은 없고 system_mode 값은 따라감
def test_rosout_warn_only():             # rcl_interfaces/msg/Log level 20 · 30 → 30 한 줄
def test_main_rejects_51_topics(tmp_path):   # main(["--config", 51개.yaml]) == 2, stderr에 "51"
def test_main_requires_dsn(monkeypatch):     # 환경 변수 없음 → 2
```

- [ ] **Step 2: 실패를 본다**

Run: `source /opt/ros/jazzy/setup.bash && source "$IPONIC_WS/install/setup.bash" && ~/venv/iponic/bin/python -m pytest pc/log_recorder/test/test_node.py -q`
Expected: FAIL(모듈 없음)

- [ ] **Step 3: `node.py` · `main.py`를 쓴다**
- [ ] **Step 4: 통과를 보고, 패키지 전체 시험과 빌드를 본다**

Run:
```bash
(cd "$IPONIC_WS" && colcon build --symlink-install --packages-select log_recorder) && source "$IPONIC_WS/install/setup.bash"
IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest pc/log_recorder/test design/logdb/tests -q
```
Expected: 모두 PASS(건너뜀 0).

- [ ] **Step 5: 손으로 한 바퀴**

Run (터미널 둘, 둘 다 ROS · install source, `FLEET_DOMAIN_ID=<내 번호> FLEET_LOCAL=1 source tools/net/net_ds.sh`):
```bash
source ~/venv/iponic/bin/activate && IPONIC_LOGDB_DSN=service=ifp_log python -m log_recorder.main
ros2 topic pub -r 2 /central/events fleet_interfaces/msg/FleetEvent "{level: WARN, source: test, code: X}" --qos-reliability reliable
```
Expected: `psql service=ifp_log_reader -c "SELECT topic, count(*) FROM topic_log GROUP BY 1"`에 `/central/events` 줄이 늘어남.

- [ ] **Step 6: 문서.** `pc/log_recorder/README.md`: 준비(Task 2 스크립트), 실행 명령(위), 설정 칸 표(`key` · `name` · `type` · `qos` · `state` · `min_level` · `max_topics`), 상태 토픽 더하는 법(`state: true` 한 줄), 시험 명령, 멈춰도 운영에 영향 없음(IR-55). 개발 규칙 실행 표에 "기록 노드 `python -m log_recorder.main`(`IPONIC_LOGDB_DSN=service=ifp_log`)" 한 줄과 로그 DB 줄. `CLAUDE.md` · `AGENTS.md`에 같은 줄.
- [ ] **Step 7: 커밋** — `git commit -m "feat(log_recorder): 구독 노드와 실행 진입점, 실행 안내"`

---

### Task 7: 질의 모음과 연결 시험 (T-1 ~ T-5)

**Files:**
- Create: `tools/logdb/queries/{01_topic_counts.sql,02_robot_state_changes.sql,03_events_and_warnings.sql,04_recorder_log.sql,05_rate_and_skew.sql,06_disk.sql}`, `tools/logdb/queries/README.md`
- Modify: `reports/로그_수집_서버/로그-수집-로드맵.md` ("결과" 절, 3단계 상태)

질의(모두 `psql service=ifp_log_reader -v from=… -v to=… -f …`로, 기본은 최근 1시간):
- `01`: 토픽별 행 수 · 처음 · 마지막 시각, 설정 토픽 중 행이 없는 것은 `recorder_log` START의 목록과 비교해 0으로 표시
- `02`: 로봇별 `data->>'state'` 바뀐 순서(`/pode*/state` · `/arm_*/state`, `lag`로 바뀐 줄만)
- `03`: `/central/events` 전부 + `/rosout` (level, name, msg)
- `04`: `recorder_log` 전부(START · GAP · DROP · BAD_ROW · STOP)
- `05`: 토픽별 초당 행 수(C-3), `ts_source`별 `recv_ts - ts` 중앙값 · 최대(C-4 참고)
- `06`: `hypertable_size('topic_log')`, `pg_database_size('ifp_log')`

- [ ] **Step 1: 질의를 쓰고 Task 6 Step 5의 데이터로 돌려 오류가 없는지 본다**

Run: `for f in tools/logdb/queries/0*.sql; do psql service=ifp_log_reader -v ON_ERROR_STOP=1 -f "$f" >/dev/null || echo "FAIL $f"; done`
Expected: FAIL 줄 없음.

- [ ] **Step 2: T-1 (모든 기본 토픽 받음).** 같은 개인 도메인(`FLEET_LOCAL=1`)에서 기록 노드를 띄우고 `ros2 launch iponic_bringup pc.launch.py use_fake:=true`, `python -m service_bridge.tools.board_trips_stub`(`/system/mode`), `/bridge/close_state`는 `ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local /bridge/close_state fleet_interfaces/msg/CloseState "{}"`. 2분 뒤 `01`을 돌린다. 통과: 15개 토픽(가짜에 발행자가 없는 토픽은 이유를 결과 절에 적음)마다 행이 있음, `/pode*/state` 행의 `ts_source`가 `recv`(sim 시각) 또는 `stamp`.
  - 실물 망 확인은 금요일 아침 `source tools/net/net_ds.sh`(도메인 6) 환경에서 `01`만 다시 본다.
- [ ] **Step 3: T-2 (켜는 순서).** 기록 노드 → 가짜 실행 순서와 그 반대를 각각 2분. 통과: 두 번 모두 `01`의 토픽 집합이 같고, 뒤에 켠 기록 노드도 LATCHED 토픽(`/fleet/zones` 등) 첫 값을 받음.
- [ ] **Step 4: T-3 (로그 DB 멈춤).** 기록 중 `docker compose -f design/logdb/compose.yaml stop` → 30초 → `start`. 통과: 기록 노드 프로세스가 살아 있음, 가짜 시나리오 결과(fleet 로그)가 멈추기 전과 같은 흐름, `04`에 GAP 1줄(since · until이 멈춘 구간), 다시 붙은 뒤 행이 이어짐.
- [ ] **Step 5: T-4 (영속).** `down` → `up` 뒤 `01`의 행 수가 줄지 않음.
- [ ] **Step 6: T-5 (50개 한도).** 51개 설정으로 `python -m log_recorder.main --config /tmp/…51.yaml`. 통과: 종료 코드 2, "51" · "50"이 든 이유 문장, 노드가 뜨지 않음(`ros2 node list`에 없음).
- [ ] **Step 7: 결과 기록.** 로드맵에 "결과" 절을 만들고 T-1 ~ T-5 통과 여부 · 잰 값(`05` · `06`)을 적는다. 하나라도 통과하지 못하면 4장 위험 줄대로 금요일은 `ros2 bag record`(같은 토픽 목록)로 대신한다고 적는다.
- [ ] **Step 8: 커밋** — `git commit -m "feat(logdb): 질의 모음, 연결 시험 T-1 ~ T-5 결과"`
