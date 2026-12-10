# 로그 서버(HTTP + JWT) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 각 PC의 `comm_log` jsonl을 보내는 도구가 토큰(JWT, EdDSA)을 붙여 관제 PC의 받는 서비스로 보내고, 받는 서비스가 검사해 로그 DB `comm_log` 표에 한 번씩만 넣게 한다.

**Architecture:** 새 ament_python 패키지 `pc/log_ingest`(ROS 의존 없음)에 공용 토큰 · 키 · 등록 목록 · 줄 검사 모듈과 받는 서비스(FastAPI, uvicorn 워커 1) · 보내는 도구(표준 라이브러리 + PyJWT)를 둔다. 표 · 계정은 `design/logdb/migrations/002_comm_log.sql`로 더하고, 기존 볼륨에는 `tools/logdb/migrate.sh`로 적용한다.

**Tech Stack:** Python 3.12, FastAPI 0.165 · uvicorn 0.54 · psycopg 3.3 · psycopg_pool 3.3(관제 PC venv `~/venv/iponic`), PyJWT 2.7 · cryptography 41(apt `python3-jwt` · `python3-cryptography`, venv에서도 보임), TimescaleDB 2.32.2-pg16, pytest · httpx.

**Spec:** `docs/superpowers/specs/2026-12-10-log-ingest-design.md` (사용자 승인 2026-12-10, 8절 검토 의견 반영본). 그 근거는 설계안 `reports/스프린트_6회차/통신-로그-기록-설계안.md` v0.7 3-3 · 3-7(메인 폴더에만 있음, 브랜치 `feat/sprint6-order-manage`).

**작업 위치:** worktree `/home/ane/dev_ws/roscamp-repo-2/.claude/worktrees/logdb-dev`, 브랜치 `feat/logdb-dev`. 모든 명령은 이 폴더에서.

## Global Constraints

- 한국어로 쓴다(주석 · 로그 문구 · 문서 · 커밋 메시지). 커밋 메시지 끝에 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- 실제 IP · 호스트 이름 · 공개키 · 개인키 · 비밀번호를 저장소에 넣지 않는다. 예시는 자리표시(`<서버 주소>`, `/home/<계정>/...`)만.
- 비밀번호를 명령 인자 · 환경 변수에 싣지 않는다(표준 입력 또는 파일). 토큰 · `Authorization` 머리를 로그 · 응답에 남기지 않는다.
- 로그 DB 포트는 `127.0.0.1:55433`만. 볼륨 `ifp_logdb_data`를 지우거나 새로 만들지 않는다(`docker compose down -v` 금지). 기존 볼륨에 스키마를 적용하기 전에 `pg_dump`.
- 보내는 도구 다시 시도: 연속 실패 1 ~ 4번째는 5초에서 두 배씩 최대 60초, **연속 5번 실패부터 5분(300초)마다 한 번**(설정 `pause_after_failures` · `pause_s`), 성공하면 5초로(사용자 2026-12-10).
- 받는 서비스: `POST /v1/comm_log`, `Authorization: Bearer <토큰>`, `Content-Type: application/x-ndjson`, `GET /v1/health`. 기본 포트 **8090**. `0.0.0.0`에 묶지 않음. uvicorn 워커 1.
- 한도: 본문 **1,048,576 바이트**, 한 요청 **1,000줄**, 한 줄 **4,096 바이트**(줄바꿈 뺀 길이), 글자 칸 **200자**.
- 토큰 칸 `sub` · `iat` · `exp` · `jti` · `bh` 모두 필수. `exp = iat + 60`, `exp - iat ≤ 60`, `leeway = 10`, `algorithms=["EdDSA"]`, `jti` = 무작위 128비트 16진수(32자), `bh` = 본문 SHA-256 소문자 16진수(64자). `jti`는 `exp + 10`초까지 기억.
- `ts` 받는 범위: 받은 시각 기준 **지난 15일 ~ 1일 뒤**, 시간대 오프셋 필수.
- 줄 칸(`comm_log.py` `_line`과 같은 19칸, 이 순서): `v, ts, seq, host, node, boot_id, up_s, system_mode, kind, side, name, target, ref, attempt, phase, result, reason, ms, limit_ms`.
- DB 계정 `comm_ingest`(INSERT만), pg 서비스 이름 `ifp_log_ingest`, 비밀번호 파일 `design/logdb/secrets/comm_ingest_password`.
- 보내는 도구는 `fastapi` · `psycopg` · `uvicorn`을 import하지 않는다(fleet PC에는 apt 패키지만 있음).
- 시험 파일 이름은 `test_ingest_*.py`(저장소 전체 `pytest`에서 다른 패키지 시험과 이름이 겹치지 않게).
- 시험 명령(DB 없는 것): `PYTHONPATH=pc/log_ingest ~/venv/iponic/bin/python -m pytest pc/log_ingest/test -q`. DB 시험은 앞에 `IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin`.

## Review Focus

설계가 직접 말하지 않았지만 쓰는 사람이 부딪히기 쉬운 경우. 각 줄의 시험은 담당 태스크에 넣었다.

1. **상태 파일이 깨졌을 때**(빈 파일 · JSON 아님): 보내는 도구는 처음부터 다 보내거나 "처음 켬"으로 되돌리지 않고, 오류를 알리고 종료 코드 2로 멈춘다(Task 7 `test_corrupt_state_stops`).
2. **보내는 도구를 같은 상태 파일로 두 번 띄움:** 두 번째는 잠금(`<state_file>.lock`, `fcntl.flock`)을 못 얻어 오류와 함께 종료 코드 2(Task 7 `test_second_instance_refused`).
3. **200인데 응답 본문이 JSON이 아니거나 칸이 빠짐:** 위치를 넘기지 않고 실패로 셈(Task 7 `test_bad_200_body_keeps_offset`).
4. **받는 서비스가 보내는 중에 꺼졌다 켜짐:** 연결 실패 동안 위치를 그대로 두고, 다시 켜진 뒤 새 토큰으로 이어 보내 줄 수가 맞음(Task 7 `test_connection_error_then_recover`, Task 8 끝까지 시험).
5. **등록 목록에 적힌 공개키 파일이 없거나 PEM이 아님:** 목록 전체를 못 읽은 것으로 보고 모든 요청을 401 `registry`로 거절(Task 2 `test_missing_key_file_rejects_all`).

---

## 파일 구조

| 파일 | 책임 | 태스크 |
|---|---|---|
| `pc/log_ingest/package.xml` · `setup.py` · `setup.cfg` · `resource/log_ingest` · `log_ingest/__init__.py` | 패키지 틀(ament_python, `pc/log_recorder`와 같은 모양) | 1 |
| `pc/log_ingest/log_ingest/token.py` | 토큰 만들기 · 확인, `jti` 기억 | 1 |
| `pc/log_ingest/log_ingest/keys.py` | 키 쌍 만들기 · 읽기 · 지문, CLI | 1 |
| `pc/log_ingest/log_ingest/registry.py` | 등록 목록(TOML) 읽기 · 다시 읽기 | 2 |
| `pc/log_ingest/log_ingest/lines.py` | 본문 나누기 · 줄 검사 | 3 |
| `design/logdb/migrations/002_comm_log.sql`, `design/logdb/compose.yaml`, `design/logdb/initdb/20_passwords.sh`, `tools/db/setup_logdb_secrets.sh`, `tools/logdb/migrate.sh`, `design/logdb/tests/test_comm_log_db.py` | 표 · 계정 · 판 · 비밀번호 · 기존 볼륨 적용 | 4 |
| `pc/log_ingest/log_ingest/store.py` | DB 넣기(요청마다 풀에서 연결, 줄 단위 되돌림) | 5 |
| `pc/log_ingest/log_ingest/server.py`, `pc/log_ingest/systemd/log-ingest.service` | 받는 서비스 · 설정 · 띄우기 | 6 |
| `pc/log_ingest/log_ingest/sender.py` | 보내는 도구 | 7 |
| (문서) `pc/log_ingest/README.md`, `design/logdb/README.md`, `docs/로그_서버_연결_및_comm_log_사용_안내.md`, `CLAUDE.md` · `AGENTS.md`, `docs/개발_규칙.md`, `pc/requirements.txt` | 설치 · 실행 · 안내 | 9 |
| (실제 볼륨 · 끝까지 시험) | 관제 PC 적용 | 8 |

---

### Task 1: 패키지 틀 · 토큰 · 키

**Files:**
- Create: `pc/log_ingest/package.xml`, `pc/log_ingest/setup.py`, `pc/log_ingest/setup.cfg`, `pc/log_ingest/resource/log_ingest`(빈 파일), `pc/log_ingest/log_ingest/__init__.py`
- Create: `pc/log_ingest/log_ingest/token.py`, `pc/log_ingest/log_ingest/keys.py`
- Test: `pc/log_ingest/test/test_ingest_token.py`, `pc/log_ingest/test/test_ingest_keys.py`

**Interfaces:**
- Produces (`token.py`):
  - 상수 `TTL_S = 60`, `LEEWAY_S = 10`
  - `class TokenError(Exception)`: 속성 `reason: str` — 값은 `"format"` · `"unknown_sub"` · `"registry"` · `"signature"` · `"claims"` · `"clock"` · `"replay"` · `"body_hash"` 중 하나
  - `body_hash(body: bytes) -> str` (SHA-256 소문자 16진수 64자)
  - `make_token(private_key: Ed25519PrivateKey, sub: str, body: bytes, now: float) -> str`
  - `@dataclass(frozen=True) class Claims: sub: str; iat: int; exp: int; jti: str; bh: str`
  - `class JtiCache`: `seen_or_add(jti: str, keep_until: float, now: float) -> bool` (이미 있으면 `True`, 없으면 넣고 `False`, 잠금 하나 안에서 확인과 넣기, 지난 것은 지움)
  - `check_token(token: str, key_for: Callable[[str], Ed25519PublicKey], jti_cache: JtiCache, started_at: float, now: float) -> Claims`
  - `check_body_hash(claims: Claims, body: bytes) -> None` (틀리면 `TokenError("body_hash")`)
- Produces (`keys.py`):
  - `generate_keypair(private_path: Path, public_path: Path) -> str` (지문을 돌려줌. 폴더가 없으면 700으로 만들고, 개인키 600 · 공개키 644. 이미 있으면 덮지 않고 `FileExistsError`)
  - `load_private_key(path: Path) -> Ed25519PrivateKey`, `load_public_key(path: Path) -> Ed25519PublicKey` (Ed25519가 아니면 `ValueError`)
  - `fingerprint(public_key: Ed25519PublicKey) -> str` (SubjectPublicKeyInfo DER의 SHA-256 16진수 앞 16자)
  - CLI `python3 -m log_ingest.keys new --private <경로> --public <경로>` (지문 출력), `python3 -m log_ingest.keys fingerprint <공개키 경로>`

- [ ] **Step 1: 패키지 틀을 만든다.** `pc/log_recorder`의 `setup.py` · `setup.cfg` · `package.xml` 모양을 따른다. 이름 `log_ingest`, 버전 `0.1.0`, 설명 "통신 기록(comm_log) 받는 서비스와 보내는 도구(HTTP + JWT)". `package.xml`: `exec_depend` `python3-jwt` · `python3-cryptography`, `test_depend` `python3-pytest`, rclpy 의존 없음. `setup.py`에 `console_scripts`는 두지 않는다(`python3 -m`으로 띄움).

- [ ] **Step 2: 실패하는 시험을 쓴다** (`test_ingest_token.py`). 키는 시험 안에서 `Ed25519PrivateKey.generate()`로 만든다. `key_for`는 `{"control": pub}.__getitem__`를 감싸 없는 `sub`면 `TokenError("unknown_sub")`.

```python
NOW = 1_765_000_000.0
STARTED = NOW - 100
BODY = b'{"v":1}\n'

def test_roundtrip():
    tok = make_token(priv, "control", BODY, NOW)
    c = check_token(tok, key_for, JtiCache(), STARTED, NOW)
    assert c.sub == "control" and c.exp - c.iat == 60 and len(c.jti) == 32
    check_body_hash(c, BODY)

def test_body_hash_mismatch():      # reason "body_hash"
def test_wrong_signature():         # 다른 키로 서명 → "signature"
def test_unknown_sub():             # sub "fleet" 미등록 → "unknown_sub", 다른 키를 대 보지 않음
def test_missing_claim():           # jti 뺀 토큰(직접 jwt.encode) → "claims"
def test_ttl_over_60():             # exp = iat + 61 → "claims"
def test_alg_none_or_hs256():       # alg none · HS256 토큰 → "signature"
def test_clock_skew_within_leeway():   # now = iat - 9 → 통과
def test_clock_future():               # now = iat - 11 → "clock"
def test_clock_expired():              # now = exp + 11 → "clock"
def test_replay_same_jti():            # 같은 토큰 두 번 → 두 번째 "replay"
def test_replay_between_exp_and_leeway():  # now = exp + 5에서 처음 받고, 같은 jti를 exp + 9에 → "replay"
def test_jti_concurrent():             # 스레드 8개가 같은 토큰을 동시에 check_token → 정확히 1개만 통과
def test_iat_before_start():           # iat < started_at → "replay"
def test_garbage_token():              # "abc" → "format"
```

`keys.py` 시험(`test_ingest_keys.py`, `tmp_path` 사용):

```python
def test_generate_modes_and_fingerprint(tmp_path):
    fp = generate_keypair(tmp_path/"k"/"a.pem", tmp_path/"k"/"a.pub.pem")
    assert len(fp) == 16 and all(c in "0123456789abcdef" for c in fp)
    assert oct((tmp_path/"k").stat().st_mode & 0o777) == "0o700"
    assert oct((tmp_path/"k"/"a.pem").stat().st_mode & 0o777) == "0o600"
    assert fingerprint(load_public_key(tmp_path/"k"/"a.pub.pem")) == fp

def test_no_overwrite(tmp_path):        # 두 번째 generate_keypair → FileExistsError
def test_openssl_key_same_fingerprint(tmp_path):
    # openssl genpkey -algorithm ed25519 / openssl pkey -pubout 로 만든 키를 읽어
    # fingerprint == openssl pkey -pubin -outform DER | sha256sum 앞 16자
def test_rejects_non_ed25519(tmp_path): # RSA 공개키 PEM → ValueError
```

- [ ] **Step 3: 실패를 확인한다.** `PYTHONPATH=pc/log_ingest ~/venv/iponic/bin/python -m pytest pc/log_ingest/test/test_ingest_token.py pc/log_ingest/test/test_ingest_keys.py -q` → import 실패.

- [ ] **Step 4: `token.py` · `keys.py`를 구현한다.** `check_token` 순서: `jwt.get_unverified_claims` 대신 `jwt.decode(token, options={"verify_signature": False})`로 `sub`만 읽음(형식이 틀리면 `"format"`) → `key_for(sub)` → `jwt.decode(token, key, algorithms=["EdDSA"], options={"require": ["sub","iat","exp","jti","bh"], "verify_exp": False, "verify_iat": False, "verify_nbf": False})` (`InvalidSignatureError` · `InvalidAlgorithmError` · `DecodeError` → `"signature"`, `MissingRequiredClaimError` → `"claims"`, `iat` · `exp`가 정수가 아니면 `"claims"`) → `exp - iat > TTL_S`면 `"claims"` → 시각: `now < iat - LEEWAY_S` 또는 `now > exp + LEEWAY_S`면 `"clock"` → `iat < started_at`면 `"replay"` → `jti_cache.seen_or_add(jti, exp + LEEWAY_S, now)`가 참이면 `"replay"`. PyJWT는 `now`를 받지 않으므로 시각 검사만 꺼 두고 설계의 `leeway=10` 규칙을 `now`로 직접 한다(받는 범위는 PyJWT `leeway=10`과 같음). `make_token`의 `jti`는 `secrets.token_hex(16)`.

- [ ] **Step 5: 시험 통과를 확인한다.** 같은 명령 → 모두 PASS.

- [ ] **Step 6: 커밋.**

```bash
git add pc/log_ingest
git commit -m "feat(log_ingest): 패키지 틀 · 토큰(EdDSA, jti 기억) · 키 쌍과 지문 (CL-12)"
```

---

### Task 2: 등록 목록

**Files:**
- Create: `pc/log_ingest/log_ingest/registry.py`
- Test: `pc/log_ingest/test/test_ingest_registry.py`

**Interfaces:**
- Consumes: `TokenError`(Task 1), `load_public_key`(Task 1)
- Produces: `class Registry(path: Path)` — `key_for(sub: str) -> Ed25519PublicKey` (Task 1의 `key_for` 자리에 그대로 넘김). 부를 때마다 `path`의 `st_mtime_ns`를 보고 바뀌었으면 다시 읽는다. 파일 형식은 `[senders.<sub>]` 아래 `public_key = "<PEM 경로>"`(TOML, `tomllib`). 읽기 실패(파일 없음 · TOML 아님 · `senders` 없음 · 공개키 파일 없음 · Ed25519 아님)면 `TokenError("registry")`를 내고, 앞 목록을 계속 쓰지 않는다(다음 부름에서 다시 시도). 등록되지 않은 `sub`면 `TokenError("unknown_sub")`.

- [ ] **Step 1: 실패하는 시험을 쓴다.**

```python
def test_reads_and_returns_key(tmp_path):        # control 하나 등록 → key_for("control")이 그 공개키
def test_unknown_sub(tmp_path):                  # → reason "unknown_sub"
def test_reload_on_change(tmp_path):             # fleet을 더해 파일을 고침(mtime 바뀜) → key_for("fleet") 됨
def test_removed_key_rejected(tmp_path):         # control을 지움 → "unknown_sub"
def test_broken_toml_rejects_all(tmp_path):      # 파일을 "[[[" 로 → control도 "registry"
def test_missing_key_file_rejects_all(tmp_path): # fleet의 public_key 경로 파일 없음 → control도 "registry"  (Review Focus 5)
def test_recovers_after_fix(tmp_path):           # 깨졌다가 고치면 다시 됨
```

mtime 해상도 때문에 고친 뒤 `os.utime(path, ns=(t, t + 1_000_000))`로 바뀐 시각을 보장한다.

- [ ] **Step 2: 실패를 확인한다.** `PYTHONPATH=pc/log_ingest ~/venv/iponic/bin/python -m pytest pc/log_ingest/test/test_ingest_registry.py -q` → import 실패.

- [ ] **Step 3: `Registry`를 구현한다.** 다시 읽기와 읽기 실패 상태는 잠금 하나로 감싼다(요청이 겹칠 수 있음).

- [ ] **Step 4: 통과를 확인한다.** 같은 명령 → PASS.

- [ ] **Step 5: 커밋.** `git add pc/log_ingest && git commit -m "feat(log_ingest): 등록 목록 — 수정 시각으로 다시 읽기, 못 읽으면 모두 거절 (CL-12)"`

---

### Task 3: 본문 나누기 · 줄 검사

**Files:**
- Create: `pc/log_ingest/log_ingest/lines.py`
- Test: `pc/log_ingest/test/test_ingest_lines.py`

**Interfaces:**
- Produces:
  - 상수 `MAX_BODY = 1_048_576`, `MAX_LINES = 1000`, `MAX_LINE = 4096`, `TEXT_MAX = 200`, `TS_PAST = timedelta(days=15)`, `TS_FUTURE = timedelta(days=1)`, `INT32_MAX = 2**31 - 1`, `INT64_MAX = 2**63 - 1`
  - `FIELDS: tuple[str, ...]` = Global Constraints의 19칸 순서
  - `class BodyError(Exception)`: `reason: str` (`"empty"` · `"utf8"` · `"no_newline"` · `"too_many_lines"`)
  - `split_body(body: bytes) -> list[bytes]` (끝이 `\n`이 아니면 `"no_newline"`, 빈 본문 `"empty"`, UTF-8 아님 `"utf8"`, 1,000줄 넘으면 `"too_many_lines"`. 줄은 `\n` 뺀 바이트)
  - `check_line(raw: bytes, now: datetime) -> tuple[dict | None, str | None]` (통과하면 `(row, None)`, 아니면 `(None, 사유)`). `row`는 `FIELDS` 키를 가진 dict이고 `ts`는 `datetime`(시간대 있음)으로 바꿔 둔다.
  - 거절 사유 문자열(응답 `rejected[].reason`에 그대로): `"too_long"` · `"json"` · `"header"` · `"fields"` · `"type:<칸>"` · `"range:<칸>"` · `"nul:<칸>"` · `"ts_format"` · `"ts_range"`

- [ ] **Step 1: 실패하는 시험을 쓴다.** 표본 줄은 `comm_log.py` `_line`과 같은 모양(`GOOD`):

```python
GOOD = {"v": 1, "ts": "2026-12-10T03:00:00.123+00:00", "seq": 1, "host": "h", "node": "service_bridge",
        "boot_id": "abc123", "up_s": 1.5, "system_mode": "TEST", "kind": "srv", "side": "client",
        "name": "submit_trip", "target": "", "ref": "T1", "attempt": 1, "phase": "answer",
        "result": "OK", "reason": "", "ms": 12.345, "limit_ms": 3000}
NOW = datetime(2026, 12, 10, 4, 0, tzinfo=timezone.utc)

def test_good_line(): row, why = check_line(enc(GOOD), NOW); assert why is None and row["seq"] == 1
def test_not_ready_nulls():          # attempt None · ms None · limit_ms 0 → 통과
def test_missing_field():            # "ms" 빠짐 → "fields"
def test_unknown_field():            # "extra" 더함 → "fields"
def test_sender_field_rejected():    # "sender" 더함 → "fields"
def test_header_line():              # {"v":1,"seq":0,"kind":"header",...} → "header"
def test_nan():                      # b'..."ms": NaN...' → "json"
def test_bool_is_not_int():          # "seq": true → "type:seq"
def test_seq_range():                # seq 0 → "range:seq", seq 2**63 → "range:seq", 2**63-1 통과
def test_int32_range():              # attempt 2**31 → "range:attempt", limit_ms -1 · 2**31 → "range:limit_ms"
def test_text_limit():               # reason 201자 → "range:reason", 200자 통과
def test_nul():                      # target "a\u0000b" → "nul:target"
def test_enum():                     # system_mode "None" → "range:system_mode", kind "action" → "range:kind", side "x" → "range:side", v 2 → "range:v"
def test_ts_no_offset():             # "2026-12-10T03:00:00" → "ts_format"
def test_ts_range():                 # NOW - 14일 통과, NOW - 16일 · NOW + 2일 → "ts_range"
def test_too_long():                 # 4,097바이트 줄 → "too_long"
def test_split_body():               # b"a\nb\n" → [b"a", b"b"]; b"a" → "no_newline"; b"" → "empty"; 1001줄 → "too_many_lines"; b"\xff\n" → "utf8"
```

- [ ] **Step 2: 실패를 확인한다.** `PYTHONPATH=pc/log_ingest ~/venv/iponic/bin/python -m pytest pc/log_ingest/test/test_ingest_lines.py -q` → import 실패.

- [ ] **Step 3: `lines.py`를 구현한다.** `json.loads(raw, parse_constant=<예외를 내는 함수>)`로 `NaN` · `Infinity`를 막는다. `bool`은 `isinstance(x, bool)`로 먼저 걸러 정수로 받지 않는다. 수 칸(`up_s` · `ms`)은 `int` · `float` 모두 받고 `math.isfinite`. 글자 칸은 `host` · `node` · `boot_id` · `system_mode` · `kind` · `side` · `name` · `target` · `ref` · `phase` · `result` · `reason`이며 `ref`만 `null`도 받는다. `ts`는 `datetime.fromisoformat`(Python 3.12) 뒤 `tzinfo is None`이면 `"ts_format"`.

- [ ] **Step 4: 통과를 확인한다.** 같은 명령 → PASS.

- [ ] **Step 5: 커밋.** `git add pc/log_ingest && git commit -m "feat(log_ingest): 줄 검사 — 19칸 · 정수 범위 · NUL · 시간대 · 지난 15일 (CL-12)"`

---

### Task 4: 로그 DB — `comm_log` 표 · 계정 · 스키마 판

**Files:**
- Create: `design/logdb/migrations/002_comm_log.sql`, `tools/logdb/migrate.sh`, `design/logdb/tests/test_comm_log_db.py`
- Modify: `design/logdb/compose.yaml`(secret `comm_ingest_password`, 볼륨 `./migrations/002_comm_log.sql:/docker-entrypoint-initdb.d/15_comm_log.sql:ro`), `design/logdb/initdb/20_passwords.sh`, `tools/db/setup_logdb_secrets.sh`, `design/logdb/tests/conftest.py`(002를 함께 적용하는 픽스처)

**Interfaces:**
- Produces: 표 `comm_log`(설계안 3-7 초안 SQL 그대로: 칸 · CHECK · `sender text NOT NULL` 기본값 없음 · `loaded_at timestamptz NOT NULL DEFAULT now()`, hypertable `by_range('ts', INTERVAL '1 day')`, 유일 색인 `comm_log_line_uq ON comm_log (boot_id, node, seq, ts)`), 표 `log_schema_version(version int PRIMARY KEY, applied_at timestamptz NOT NULL DEFAULT now())`에 1 · 2 행(`ON CONFLICT DO NOTHING`), 계정 `comm_ingest`(NOLOGIN으로 만들고 로그인은 비밀번호 단계가 켬). 권한: `GRANT CONNECT ON DATABASE <현재 DB> TO comm_ingest`, `GRANT USAGE ON SCHEMA public TO comm_ingest`, `GRANT INSERT ON comm_log TO comm_ingest`, `GRANT SELECT ON comm_log TO log_reader`, `REVOKE ALL ON comm_log FROM PUBLIC`, 표 주인 `log_owner`(`log_db.sql`의 다른 표와 같게).
- Produces: 픽스처 `log_db_v2`(`conftest.py`): `log_db.sql` + `002_comm_log.sql`을 적용한 새 DB의 DSN. Task 5가 쓴다.
- Produces: pg 서비스 `[ifp_log_ingest]`(host 127.0.0.1, port 55433, dbname ifp_log, user comm_ingest)와 `~/.pgpass` 줄.

- [ ] **Step 1: 실패하는 DB 시험을 쓴다** (`test_comm_log_db.py`, 기존 `test_log_db.py`의 `q` · `as_role` 도우미 방식을 따른다).

```python
def test_tables(log_db_v2):            # comm_log hypertable 1개, log_schema_version 행 {1, 2}
def test_reapply_same(log_db_v2):      # 002를 한 번 더 적용해도 오류 없음, 판 행 2개 그대로
def test_fresh_equals_upgrade():       # (가) 빈 DB에 log_db.sql + 002, (나) 빈 DB에 log_db.sql → 행 넣기 → 002
                                       #  두 DB의 comm_log 칸 정의 · 색인 · 권한(information_schema / pg_indexes /
                                       #  has_table_privilege) 비교가 같음, (나)의 topic_log · recorder_log 행 수 그대로
def test_ingest_insert_only(log_db_v2):   # SET ROLE comm_ingest: comm_log INSERT 됨, SELECT · UPDATE · DELETE 거절
def test_ingest_cannot_touch_others(log_db_v2):  # comm_ingest로 topic_log · recorder_log INSERT 거절
def test_on_conflict_as_ingest(log_db_v2):  # comm_ingest로 같은 줄 두 번 INSERT ... ON CONFLICT DO NOTHING RETURNING 1
                                            #  → 첫 번째 1행, 두 번째 0행, 오류 없음 (K-1)
def test_checks(log_db_v2):            # seq 0 · ms -1 · system_mode 'X' · reason 201자 → CHECK 위반
def test_reader_can_select(log_db_v2): # SET ROLE log_reader: comm_log SELECT 됨
```

- [ ] **Step 2: 실패를 확인한다.** `IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest design/logdb/tests/test_comm_log_db.py -q` → 픽스처 · 파일 없음으로 실패(로그 DB 컨테이너가 떠 있어야 함: `docker compose -f design/logdb/compose.yaml ps`).

- [ ] **Step 3: `002_comm_log.sql`을 쓴다.** `log_db.sql`처럼 여러 번 적용해도 같은 결과(`IF NOT EXISTS`, 역할은 `DO $$ ... IF NOT EXISTS (SELECT 1 FROM pg_roles ...)`). 머리 주석에 "적용: 새 볼륨은 compose가 15번으로, 기존 볼륨은 tools/logdb/migrate.sh".

- [ ] **Step 4: 비밀번호 · compose를 고친다.**
  - `setup_logdb_secrets.sh`: `setup_user comm_ingest`와 `add_section ifp_log_ingest ifp_log comm_ingest`를 더하고 머리 주석의 파일 목록을 고친다.
  - `20_passwords.sh`: 계정 목록에 `comm_ingest`를 더하고, 비밀번호를 `-v pw=...` 인자로 넘기던 것을 표준 입력으로 바꾼다: 먼저 `[[ "$pw" =~ ^[A-Za-z0-9]{16,}$ ]]`가 아니면 오류로 끝내고(따옴표가 SQL에 섞이지 않게), 그 뒤 `printf "ALTER ROLE %s WITH LOGIN PASSWORD '%s';\n" "$role" "$pw" | psql ...`. `printf`는 bash 내장이라 프로세스 인자에 남지 않는다. `setup_logdb_secrets.sh`가 만드는 비밀번호는 영숫자 32자라 이 검사를 통과한다.
  - `compose.yaml`: secret `comm_ingest_password`와 15번 마운트.
- [ ] **Step 5: `tools/logdb/migrate.sh`를 쓴다.** 순서: ① `design/logdb/secrets/comm_ingest_password`가 없으면 "먼저 setup_logdb_secrets.sh" 안내 뒤 종료 1 ② `docker compose -f design/logdb/compose.yaml exec -T db pg_dump -U postgres -Fc ifp_log > ~/iponic_backups/logdb/ifp_log_<YYYYmmdd-HHMMSS>.dump`(폴더 700, 파일 600, 크기 0이면 종료 1) ③ `... exec -T db psql -U postgres -d ifp_log -v ON_ERROR_STOP=1 < design/logdb/migrations/002_comm_log.sql` ④ 비밀번호를 Step 4와 같은 표준 입력 방식으로 `ALTER ROLE comm_ingest WITH LOGIN PASSWORD ...` ⑤ `log_schema_version` · `topic_log` · `recorder_log` 행 수를 찍음(②보다 앞에서 한 번, 끝에서 한 번 세어 다르면 종료 1). 이 PC에는 `psql` · `pg_dump`가 없으므로 모두 `docker compose exec -T db`로 한다. `set -euo pipefail`, 비밀번호를 찍지 않는다. **실제 볼륨에는 이 태스크에서 돌리지 않는다(Task 8).**

- [ ] **Step 6: 통과를 확인한다.** Step 2 명령 → PASS. 기존 시험도 함께: `IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest design/logdb/tests pc/log_recorder/test -q` → 실패 0. `bash -n tools/logdb/migrate.sh tools/db/setup_logdb_secrets.sh design/logdb/initdb/20_passwords.sh` → 출력 없음.

- [ ] **Step 7: 커밋.** `git add design/logdb tools/logdb/migrate.sh tools/db/setup_logdb_secrets.sh && git commit -m "feat(logdb): comm_log 표 · comm_ingest 계정(INSERT만) · 스키마 판 002, 기존 볼륨 적용 스크립트 (CL-12)"`

---

### Task 5: DB 넣기

**Files:**
- Create: `pc/log_ingest/log_ingest/store.py`
- Test: `pc/log_ingest/test/test_ingest_store_db.py` (DB 시험, `IFP_LOGDB_ADMIN_DSN` 없으면 건너뜀. 픽스처는 `design/logdb/tests/conftest.py`의 방식을 따라 이 폴더의 `conftest.py`에 같은 일을 하는 `log_db_v2`를 둔다 — 시험 폴더 간 import를 하지 않음)

**Interfaces:**
- Consumes: `check_line`이 만든 `row` dict(Task 3, `ts`는 `datetime`)
- Produces:
  - `class StoreUnavailable(Exception)` (값 오류가 아닌 DB 오류 · 연결 실패)
  - `@dataclass class InsertResult: inserted: list[int]; duplicate: list[int]; rejected: list[tuple[int, str]]` (번호는 넘긴 `rows` 안 순번, 0부터)
  - `class Store(conninfo: str, max_size: int = 4)`: `insert(rows: list[dict], sender: str) -> InsertResult`, `ping() -> bool`, `close() -> None`. 내부 `psycopg_pool.ConnectionPool(conninfo, min_size=1, max_size=max_size, open=True, timeout=5)`.
  - `insert`는 요청 하나 = 트랜잭션 하나. 줄마다 SAVEPOINT(`conn.transaction()` 중첩)를 열고 `INSERT INTO comm_log (19칸 + sender) VALUES (...) ON CONFLICT DO NOTHING RETURNING 1`. 행이 돌아오면 inserted, 없으면 duplicate. `psycopg.errors.DataError` · `IntegrityError`(유일성 위반 23505는 오지 않음 — `ON CONFLICT`가 막음)면 그 줄만 되돌리고 `rejected`에 `"db:<sqlstate>"`. 그 밖의 오류(`OperationalError` · 권한 42501 · 디스크 53xxx · 시간 초과 57014 · 풀 시간 초과)는 트랜잭션 전체를 되돌리고 `StoreUnavailable`. 커밋이 끝난 뒤에만 결과를 돌려준다.

- [ ] **Step 1: 실패하는 시험을 쓴다.** `Store`는 픽스처 DSN에 `options='-c role=comm_ingest'`를 붙여 만든다(관리자 연결로 들어가되 `comm_ingest` 권한으로 실행. 실제 로그인 시험은 Task 8).

```python
def test_insert_and_duplicate(log_db_v2):   # 3줄 → inserted [0,1,2]; 같은 3줄 다시 → duplicate [0,1,2]
def test_sender_and_loaded_at(log_db_v2):   # DB의 sender == "control", loaded_at 채워짐
def test_value_error_only_that_row(log_db_v2):
    # 가운데 줄만 DB CHECK에 걸리게(검사를 우회해 직접 만든 row, 예: ms -1) → inserted [0,2], rejected [(1,"db:23514")]
def test_permission_error_is_unavailable(log_db_v2):
    # role=log_reader로 만든 Store → StoreUnavailable, comm_log 행 0
def test_overlapping_requests(log_db_v2):
    # 스레드 둘: 하나는 정상 100줄, 하나는 권한 없는 Store로 실패 → 정상 100줄은 모두 저장
    # 같은 Store로 두 스레드가 동시에 각 100줄 → 200줄 저장, 서로 섞여 되돌려지지 않음
def test_commit_then_resend(log_db_v2):     # insert 성공 뒤(응답을 잃은 셈) 같은 rows 다시 → 모두 duplicate, 행 수 그대로
def test_unreachable():                     # conninfo "host=127.0.0.1 port=1 connect_timeout=1" → ping() False, insert → StoreUnavailable
```

- [ ] **Step 2: 실패를 확인한다.** `IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin PYTHONPATH=pc/log_ingest ~/venv/iponic/bin/python -m pytest pc/log_ingest/test/test_ingest_store_db.py -q` → import 실패.
- [ ] **Step 3: `store.py`를 구현한다.**
- [ ] **Step 4: 통과를 확인한다.** 같은 명령 → PASS. `IFP_LOGDB_ADMIN_DSN` 없이 돌리면 이 파일은 모두 SKIP.
- [ ] **Step 5: 커밋.** `git add pc/log_ingest && git commit -m "feat(log_ingest): DB 넣기 — 요청마다 풀 연결 · 트랜잭션, 값 오류만 줄 단위 되돌림 (CL-12)"`

---

### Task 6: 받는 서비스

**Files:**
- Create: `pc/log_ingest/log_ingest/server.py`, `pc/log_ingest/systemd/log-ingest.service`
- Test: `pc/log_ingest/test/test_ingest_server.py`

**Interfaces:**
- Consumes: `check_token` · `check_body_hash` · `JtiCache` · `TokenError`(Task 1), `Registry`(Task 2), `split_body` · `check_line` · `BodyError` · `MAX_BODY`(Task 3), `Store` · `InsertResult` · `StoreUnavailable`(Task 5)
- Produces:
  - `create_app(registry, store, *, started_at: float, clock: Callable[[], float] = time.time) -> FastAPI` (`store`는 `insert(rows, sender) -> InsertResult` · `ping() -> bool`를 가진 아무 객체)
  - `@dataclass class ServerConfig: listen: list[str]; port: int = 8090; registry: Path; pg_service: str = "ifp_log_ingest"`, `load_server_config(path: Path) -> ServerConfig` (TOML. `listen`에 `"0.0.0.0"` · `"::"`가 있으면 `ValueError`)
  - `main(argv: list[str] | None = None) -> int` — `--config <경로>`(기본 `/etc/iponic/log_ingest/server.toml`). 주소마다 소켓을 만들어 `uvicorn.Server(uvicorn.Config(app, workers=1, access_log=False, log_level="info")).run(sockets=[...])`.
- 응답(설계 4-2): 200 `{"inserted": n, "duplicate": m, "rejected": [{"line": i, "reason": s}]}`(`line`은 1부터), 401 `{"error": "token", "reason": s}`(`reason == "clock"`이면 `"server_time"`(ISO 8601) 더함), 413 `{"error": "too_large"}`, 400 `{"error": "body", "reason": s}`, 503 `{"error": "db"}`. 처리 순서: 머리 `Authorization: Bearer` 없음 · 모양 틀림 → 401 `format` → `check_token` → 본문을 `request.stream()`으로 읽으며 `MAX_BODY` 넘으면 413 → `check_body_hash` → `split_body` → 줄마다 `check_line` → 통과한 줄만 `run_in_threadpool(store.insert, rows, claims.sub)` → 응답(거절 번호를 원래 줄 번호로 되돌림). `GET /v1/health` → `{"ok": true, "db": store.ping()}`.
- 로그: 요청마다 INFO 한 줄(`sub`, 줄 수, inserted · duplicate · rejected 수, 상태 코드). 토큰 · 머리 · 본문은 남기지 않는다.

- [ ] **Step 1: 실패하는 시험을 쓴다.** `fastapi.testclient.TestClient`, 가짜 저장소(`FakeStore`: 받은 rows를 기억, `fail=True`면 `StoreUnavailable`), 시험 키 · `Registry`(tmp_path), `clock`은 고정 시각.

```python
def test_ok(): r = post(lines(3)); assert r.status_code == 200 and r.json() == {"inserted": 3, "duplicate": 0, "rejected": []}
def test_counts_sum(): # 정상 2줄 + 틀린 줄 1줄(가운데) → rejected == [{"line": 2, "reason": "fields"}], inserted + duplicate + len(rejected) == 3
def test_no_auth_header():        # 401 reason "format"
def test_unknown_sub():           # 401 "unknown_sub"
def test_clock(): r = post(..., token_now=NOW - 30); assert r.status_code == 401 and r.json()["reason"] == "clock" and "server_time" in r.json()
def test_replay():                # 같은 토큰 두 번 → 두 번째 401 "replay"
def test_body_hash():             # 다른 본문 → 401 "body_hash"
def test_too_large_with_length(): # 1,048,577바이트 → 413
def test_too_large_chunked():     # Content-Length 없이 제너레이터 본문 1,048,577바이트 → 413
def test_body_errors():           # 끝 줄바꿈 없음 · 빈 본문 · 1001줄 → 400 각 reason
def test_db_down():               # FakeStore(fail=True) → 503, 응답 본문에 토큰 없음
def test_registry_broken():       # 등록 파일을 깨뜨림 → 401 "registry"
def test_health():                # {"ok": True, "db": True}
def test_no_token_in_logs(caplog):# 성공 · 실패 요청 뒤 caplog 전체에 토큰 문자열 · "Bearer" 없음
def test_config_rejects_any_addr(tmp_path):  # listen ["0.0.0.0"] → ValueError
```

- [ ] **Step 2: 실패를 확인한다.** `PYTHONPATH=pc/log_ingest ~/venv/iponic/bin/python -m pytest pc/log_ingest/test/test_ingest_server.py -q` → import 실패.
- [ ] **Step 3: `server.py`를 구현한다.** `main`은 `Registry(cfg.registry)`, `Store(f"service={cfg.pg_service}")`, `started_at=time.time()`로 앱을 만든다.
- [ ] **Step 4: systemd 유닛 예시를 쓴다.** `User=<전용 계정>`, `ExecStart=/home/<전용 계정>/venv/iponic/bin/python -m log_ingest.server --config /etc/iponic/log_ingest/server.toml`, `Environment=PYTHONPATH=/home/<전용 계정>/<작업 공간>/install/log_ingest/lib/python3.12/site-packages`, `Restart=on-failure`, `RestartSec=5`. 자리표시만 쓰고, 파일 머리에 "자리표시를 바꾼 뒤 `systemd-analyze verify`" 주석.
- [ ] **Step 5: 통과를 확인한다.** Step 2 명령 → PASS. 자리표시를 임시 값으로 바꾼 사본을 scratchpad에 만들어 `systemd-analyze verify <사본>` → 실행 경로 오류 없음(파일이 없다는 경고는 사본 경로라 괜찮음, 결과를 보고에 적음).
- [ ] **Step 6: 커밋.** `git add pc/log_ingest && git commit -m "feat(log_ingest): 받는 서비스 — POST /v1/comm_log, 토큰 → 크기 → bh → 줄 검사 → 넣기, systemd 예시 (CL-12)"`

---

### Task 7: 보내는 도구

**Files:**
- Create: `pc/log_ingest/log_ingest/sender.py`
- Test: `pc/log_ingest/test/test_ingest_sender.py`

**Interfaces:**
- Consumes: `make_token`(Task 1), `load_private_key`(Task 1), `MAX_LINES` · `MAX_BODY`(Task 3 상수만. `lines.py`는 표준 라이브러리만 쓰므로 import해도 됨)
- Produces:
  - `@dataclass class SenderConfig: server_url: str; sub: str; private_key: Path; comm_log_dir: Path; state_file: Path; interval_s: float = 5.0; pause_after_failures: int = 5; pause_s: float = 300.0; since: datetime | None = None; until: datetime | None = None`, `load_sender_config(path: Path) -> SenderConfig` (TOML, 기본값은 설계 4-6: `comm_log_dir` `~/iponic_logs/comm`, `state_file` `~/.local/state/iponic/log_ingest_sender.json`, `~` 펼침. `since` · `until`은 시간대 있는 ISO 8601)
  - `class StateError(Exception)`
  - `class State`: `load(path: Path) -> State` (없으면 빈 상태, 있는데 JSON이 아니거나 모양이 틀리면 `StateError`), `save() -> None`(임시 파일 + `os.replace` + fsync), 파일 이름마다 `{"dev": int, "ino": int, "head": str, "offset": int}`, `initialized: bool`
  - `Send = Callable[[bytes, str], tuple[int, dict | None]]` (본문, 토큰 → 상태 코드, JSON 또는 `None`). 실제 구현 `http_send(server_url: str, timeout_s: float = 10.0) -> Send`(`urllib.request`로 `<server_url>/v1/comm_log`에 POST, 머리 `Authorization: Bearer` · `Content-Type: application/x-ndjson`, `URLError` · 시간 초과는 상태 코드 0)
  - `next_delay(cfg: SenderConfig, failures: int) -> float` (연속 실패 수 → 다음 시도까지 초. 0이면 `interval_s`, 1 ~ `pause_after_failures - 1`이면 `min(interval_s * 2**failures, 60)`, `pause_after_failures` 이상이면 `pause_s`)
  - `run_once(cfg: SenderConfig, state: State, send: Send, now: float, *, stale_s: float = 300.0) -> bool` (모든 파일의 보낼 줄을 끝까지 보냈으면 `True`)
  - `run_forever(cfg: SenderConfig, state: State, send: Send, *, sleep: Callable[[float], None] = time.sleep, clock: Callable[[], float] = time.time, cycles: int | None = None) -> None` (계속 모드 루프. `cycles`는 시험용 주기 수 상한)
  - `main(argv: list[str] | None = None) -> int` — `--config`, `--once`, `--from-start`. 종료 코드: 0 정상, 1 `--once`에서 못 보낸 묶음이 남음, 2 설정 · 상태 · 잠금 오류.
- 동작(설계 4-6, 검토 1 · 2 반영):
  - 처음 켤 때(상태 파일 없음, `--from-start` 아님) `since`가 없으면 폴더의 모든 `*.jsonl`을 "현재 끝까지 보냄"(마지막 완성 줄 끝)으로 적고 `initialized=True`를 저장한 뒤 시작. `since`가 있으면 위치 0부터 읽되 `ts`가 `[since, until)` 밖인 줄은 보내지 않고 위치만 넘김.
  - 대상: `comm_log_dir`의 `*.jsonl`을 이름 순으로(`rejected.jsonl`은 상태 폴더에 있으므로 섞이지 않음).
  - 파일 알아보기: 상태의 `dev` · `ino` · `head`(첫 줄 바이트 SHA-256) 중 하나가 다르거나 크기 < `offset`이면 새 파일로 보고 0부터.
  - 읽기: `offset`부터. 머리 줄(`"kind":"header"` · `seq` 0)은 건너뛰고 위치만 넘김. 끝에 `\n` 없는 마지막 줄: 파일 `st_mtime`이 `now - stale_s`보다 최근이면 미룸, 아니면 보내지 않고 `rejected.jsonl`에 `incomplete_line`으로 적고 위치를 넘김.
  - 묶기: `MAX_LINES`줄 · `MAX_BODY`바이트까지. 요청마다 `make_token(key, sub, body, time.time())`.
  - 결과: 200이고 JSON이 `inserted` · `duplicate` · `rejected`를 갖고 `inserted + duplicate + len(rejected)`가 보낸 줄 수와 같을 때만 처리됨. 거절 줄을 `rejected.jsonl`(`state_file`과 같은 폴더)에 `{"file", "offset", "reason", "line"}`으로 쓰고 flush · fsync한 뒤 위치를 넘기고 상태를 저장. 413이면 묶음을 반으로(1줄이면 그 줄을 `rejected.jsonl`에 `too_large`로). 401 `clock`이면 WARN 한 줄(서버 시각 포함). 그 밖(0 · 401 · 400 · 5xx · 모양 틀린 200)은 위치를 그대로 두고 이번 주기를 끝냄.
  - 계속 모드: `run_once`가 `False`면 연속 실패 수를 1 늘리고, `True`면 0으로. 다음 시도까지 `next_delay`만큼 쉼. 413으로 묶음을 줄이는 것은 한 주기 안의 일이라 실패로 세지 않음. 연속 실패가 `pause_after_failures`에 닿는 순간 WARN 한 줄(`연속 N번 실패, M분 뒤 다시 시도`, 마지막 실패 사유), 쉬는 동안 같은 실패는 다시 적지 않음, 성공으로 돌아오면 INFO 한 줄(사용자 2026-12-10: 계속된 시도 막기).
  - 잠금: `<state_file>.lock`에 `fcntl.flock(LOCK_EX | LOCK_NB)`. 못 얻으면 종료 코드 2.
  - 로그: 토큰을 남기지 않음.

- [ ] **Step 1: 실패하는 시험을 쓴다.** 가짜 `send`(받은 본문 기록, 정해 둔 응답 순서대로 돌려줌), `tmp_path`의 jsonl(머리 줄 + Task 3 `GOOD` 모양 줄), 시험 키.

```python
def test_first_run_skips_existing(tmp_path):     # 이미 있는 파일 3줄 → 처음 run_once는 아무것도 안 보냄;
                                                 # 그 파일에 2줄을 붙이면 다음 run_once가 그 2줄만 보냄 (검토 1)
def test_new_file_after_start(tmp_path):         # 시작 뒤 생긴 파일은 처음부터(머리 줄 빼고) 보냄
def test_since_until_by_line_ts(tmp_path):       # since · until 사이 줄만 본문에 들어감
def test_header_skipped(tmp_path):               # 본문에 "header" 없음, 위치는 머리 줄 뒤로
def test_incomplete_line_waits(tmp_path):        # 끝 줄 \n 없음, mtime 최근 → 그 줄 안 보내고 위치는 그 앞
def test_incomplete_line_stale(tmp_path):        # mtime 6분 전 → 안 보내고 rejected.jsonl에 incomplete_line, 위치는 끝
def test_good_and_incomplete_same_file(tmp_path):# 정상 3줄은 보내고 끝 줄만 위 규칙
def test_batching(tmp_path):                     # 2,500줄 → 묶음 3개(1000 · 1000 · 500), 1 MiB 넘지 않음
def test_413_halves(tmp_path):                   # 첫 응답 413 → 다음 본문 줄 수가 반
def test_rejected_written_before_offset(tmp_path):  # 200 + rejected 1 → rejected.jsonl에 줄, 상태 offset 끝
def test_rejected_write_fail_keeps_offset(tmp_path):# rejected.jsonl 경로를 쓰기 불가로 → offset 그대로, run_once False
def test_count_mismatch_keeps_offset(tmp_path):  # 200인데 inserted+duplicate+rejected != 보낸 줄 → offset 그대로
def test_bad_200_body_keeps_offset(tmp_path):    # 200인데 JSON None → offset 그대로   (Review Focus 3)
def test_connection_error_then_recover(tmp_path):# 상태 0 → offset 그대로; 다음 run_once 200 → 같은 줄 보내고 offset 끝  (Review Focus 4)
def test_replaced_same_name(tmp_path):           # 같은 이름을 새 내용(크기 같거나 큼, 첫 줄 다름)으로 교체 → 0부터 다시 (검토 1)
def test_next_delay():                           # interval 5, after 5, pause 300: 실패 0 → 5, 1 → 10, 2 → 20, 3 → 40, 4 → 60, 5 → 300, 9 → 300
def test_pause_after_failures(tmp_path, caplog): # 계속 모드 루프를 가짜 sleep · 늘 상태 0인 send로 7주기 돌림 → sleep 값 [10,20,40,60,300,300,300],
                                                 # "연속 5번 실패" WARN이 정확히 1번; 8번째 주기에 200 → 다음 sleep 5, INFO 1번
def test_once_sends_all_batches(tmp_path):       # main(["--once"]) → 2,500줄 모두, 종료 코드 0
def test_once_exit_code_on_failure(tmp_path):    # 두 번째 묶음에서 503 → 종료 코드 1
def test_corrupt_state_stops(tmp_path):          # 상태 파일 "{" → main 종료 코드 2, 아무것도 안 보냄  (Review Focus 1)
def test_second_instance_refused(tmp_path):      # 잠금을 잡은 채 main → 종료 코드 2  (Review Focus 2)
def test_token_per_request(tmp_path):            # 묶음마다 토큰이 다르고, bh가 그 본문의 해시
def test_no_server_libs():                       # 새 파이썬(subprocess)에서 import log_ingest.sender 뒤
                                                 # sys.modules에 fastapi · psycopg · uvicorn 없음
```

- [ ] **Step 2: 실패를 확인한다.** `PYTHONPATH=pc/log_ingest ~/venv/iponic/bin/python -m pytest pc/log_ingest/test/test_ingest_sender.py -q` → import 실패.
- [ ] **Step 3: `sender.py`를 구현한다.** `ts` 고르기는 줄을 `json.loads`해서 `ts`만 본다(그 밖의 검사는 받는 쪽 몫). JSON이 아닌 완성 줄은 그대로 보내 받는 쪽이 `json`으로 거절하게 한다.
- [ ] **Step 4: 통과를 확인한다.** 같은 명령 → PASS. 시스템 파이썬으로도: `PYTHONPATH=pc/log_ingest /usr/bin/python3 -c "import log_ingest.sender"` → 오류 없음(fleet PC와 같은 조건).
- [ ] **Step 5: 커밋.** `git add pc/log_ingest && git commit -m "feat(log_ingest): 보내는 도구 — 줄 기준 고르기 · 파일 알아보기 · 건수 확인 뒤 위치 · 거절 기록 · 잠금 (CL-12)"`

---

### Task 8: 관제 PC 적용과 끝까지 시험

**이 태스크는 저장소 밖(실제 로그 DB 볼륨, 홈 폴더의 `~/.pgpass` · `~/.pg_service.conf` · `~/.config` · `/etc`)을 바꾼다. 시작 전에 사용자 확인을 받는다.** `/etc` 쓰기가 필요하면 대신 `~/.config/iponic/log_ingest/`에 두고 `--config`로 준다.

**Files:**
- Create: `tools/logdb/e2e_ingest.sh` (끝까지 시험 스크립트, 실제 볼륨 · 실제 계정 사용)

- [ ] **Step 1: 비밀번호 · pg 서비스를 준비한다.** `bash tools/db/setup_logdb_secrets.sh` → `comm_ingest` 파일 · `~/.pgpass` 줄 · `[ifp_log_ingest]`가 더해지고 나머지는 "건너뜀".
- [ ] **Step 2: 기존 볼륨에 적용한다.** `bash tools/logdb/migrate.sh` → 백업 파일 경로와 크기(> 0), `log_schema_version` 1 · 2, `topic_log` · `recorder_log` 행 수가 적용 전과 같음. 그 뒤 `docker compose -f design/logdb/compose.yaml up -d`(새 secret 때문에 컨테이너만 다시 만들어짐, 볼륨 그대로) → `docker volume ls`에 `ifp_logdb_data` 그대로, `topic_log` · `recorder_log` 행 수 그대로.
- [ ] **Step 3: `comm_ingest`로 직접 로그인해 확인한다**(검토 6). `~/venv/iponic/bin/python -c` 로 `psycopg.connect("service=ifp_log_ingest")` → `comm_log`에 한 줄 `INSERT ... ON CONFLICT DO NOTHING RETURNING 1` 두 번(1행, 0행), `topic_log` INSERT는 권한 오류. 넣은 시험 줄은 관리자 연결로 지운다(`boot_id = 'e2e-check'`).
- [ ] **Step 4: 끝까지 시험 스크립트를 쓰고 돌린다** (`tools/logdb/e2e_ingest.sh`). scratchpad 임시 폴더에 키 쌍(`python3 -m log_ingest.keys new`) · 등록 목록(`sub` `e2e`) · 서버 설정(`listen ["127.0.0.1"]`, 포트 18090) · 보내는 설정(`since` = 지금 − 1시간, 시험용 `comm_log_dir` · 상태 파일)을 만들고, 받는 서비스를 띄운 뒤:
  1. 표본 jsonl 두 파일(머리 줄 + 1,500줄, `boot_id` `e2e-<무작위>`) → `sender --once` → 종료 코드 0, DB `comm_log`에서 그 `boot_id`의 행 수 = 파일 줄 수 − 머리 줄, `sender = 'e2e'`.
  2. 같은 설정으로 `--from-start --once` → 행 수 그대로.
  3. 받는 서비스를 끈 채 줄 100개를 더하고 `--once` → 종료 코드 1, 다시 켜고 `--once` → 종료 코드 0, 행 수 +100. (Review Focus 4)
  4. 끝나면 받는 서비스를 끄고, 관리자 연결로 그 `boot_id`의 행을 지우고, 임시 폴더를 지운다.
  스크립트는 결과 줄만 찍고 실패하면 종료 코드 1.
- [ ] **Step 5: 12-12용 실제 설정을 만든다(사용자 확인 뒤).** 관제 PC: 키 쌍 `control`(`~/.config/iponic/log_ingest/sender_key.pem`), 등록 목록 · 서버 설정(`listen ["127.0.0.1"]`, 포트 8090), 보내는 설정(시험용 `comm_log_dir`). 지문을 사용자에게 보여 준다. 값은 저장소에 넣지 않는다.
- [ ] **Step 6: 커밋.** `git add tools/logdb/e2e_ingest.sh && git commit -m "test(log_ingest): 관제 PC 끝까지 시험 스크립트 — 줄 수 · 다시 보냄 · 서비스 꺼짐 (CL-12)"`

---

### Task 9: 문서

**Files:**
- Create: `pc/log_ingest/README.md`
- Modify: `design/logdb/README.md`, `docs/로그_서버_연결_및_comm_log_사용_안내.md`, `CLAUDE.md`, `AGENTS.md`, `docs/개발_규칙.md`, `pc/requirements.txt`

- [ ] **Step 1: `pc/log_ingest/README.md`를 쓴다.** 무엇(받는 서비스 · 보내는 도구) · 설치(관제 PC: venv, `colcon build --packages-select log_ingest`, `setup_logdb_secrets.sh` → `migrate.sh`, 서버 설정 · 등록 목록 예시(자리표시), 전용 OS 계정 · systemd 설치와 `systemd-analyze verify`, 12-12에는 터미널 실행 가능하나 그때는 관리자 계정 자격증명이 같은 계정에 있다는 점; fleet PC: apt `python3-jwt` · `python3-cryptography`, 키 쌍 만들기 · 지문 말로 대조 · 공개키 전달(저장소 밖, 메신저 가능), 보내는 설정 예시, 시험 뒤 `since`를 시험 시작 전으로 적고 `--once`, **12-27 전에**) · 실행 명령 · 응답 · 오류 코드 표 · 다시 시도 규칙(연속 5번 실패면 5분마다 한 번, 설정으로 바꾸는 법, 그 WARN 줄이 보이면 볼 곳, 12-12에는 받는 서비스를 먼저 띄운 뒤 보내는 도구를 띄움 — 늦게 띄우면 첫 전송이 최대 5분 늦어짐) · 12-12 절차(시험용 `comm_log_dir` · 상태 파일, 시작 전 폴더 비우기, 끝난 뒤 파일 줄 수 − 머리 줄 = DB 줄 수 대조 질의) · 방화벽(K-8, LAN을 열 때 ufw 예, 자리표시) · `rejected.jsonl` 읽는 법.
- [ ] **Step 2: 다른 문서를 고친다.**
  - `design/logdb/README.md`: `comm_log` 표 · `comm_ingest` · `ifp_log_ingest` · `migrate.sh` · 스키마 판.
  - 안내 문서: 0 · 0-1 · 3절의 "아직 안 만듦"을 "있음(`pc/log_ingest`)"으로, 3절에 경로 · 포트 · 응답 · 오류 코드(설계 4-2)와 지난 15일 · 12-27 · 줄 기준 고르기를 적고 판을 v0.2로, 판 기록 한 줄.
  - `CLAUDE.md` · `AGENTS.md`: 안내판에 `로그 서버(받는 서비스 · 보내는 도구) 설치 · 실행 | pc/log_ingest/README.md` 한 줄(두 파일 같게).
  - `docs/개발_규칙.md`: 실행 줄(받는 서비스 · 보내는 도구).
  - `pc/requirements.txt`: `PyJWT==2.7.0`, `cryptography==41.0.7` 주석 "(apt python3-jwt · python3-cryptography와 같은 판, 보내는 도구 · 받는 서비스)".
- [ ] **Step 3: 링크 · 비밀을 확인한다.** `grep -rnE "192\.168|10\.[0-9]+\.[0-9]+\.[0-9]+|BEGIN (PUBLIC|PRIVATE)|$(hostname)" pc/log_ingest docs design/logdb tools/logdb` → 출력 없음. 새 문서의 상대 링크가 `git ls-files`에 있는 파일을 가리킴.
- [ ] **Step 4: 모든 시험을 돌린다.** `source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-up-to log_recorder log_ingest && source install/setup.bash && ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin ~/venv/iponic/bin/python -m pytest pc/log_ingest/test pc/log_recorder/test design/logdb/tests -q` → 실패 0, 건너뜀 0.
- [ ] **Step 5: 커밋.** `git add pc/log_ingest/README.md design/logdb/README.md docs CLAUDE.md AGENTS.md pc/requirements.txt && git commit -m "docs(log_ingest): 설치 · 실행 안내, 안내 문서 v0.2(로그 서버 있음), 안내판 · 개발 규칙 (CL-12)"`

---

## 끝난 뒤 (진행자)

- 최신 `origin/dev`를 다시 합치고 시험을 다시 돌린다.
- 전체 브랜치 최종 검토 뒤 push · PR은 사용자에게 묻는다.
- 끝 보고에 적을 것: 원본 문서에서 바뀔 줄(설계안 CL-01 "12-12까지 jsonl만" · 3-7 ±7일 → 지난 15일, fleet 개발 요청 F-24 "12-27 전"), 12-11 통합 실행에서 `feat/sprint6-order-manage`의 실제 브리지 · central jsonl을 보내 볼 것.
