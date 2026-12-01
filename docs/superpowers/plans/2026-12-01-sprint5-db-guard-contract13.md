# 스프린트 5 첫 묶음 (G1 · contract 1.2 · F-1) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 시험 DB를 이 PC 안으로 닫고 비밀번호를 저장소 밖으로 뺍니다. contract 1.2(`ReportOrder.reason`, `OPERATOR_ABORT`)를 올리고, fleet이 central의 `NOT_READY` 거절만 다시 보내게 합니다.

**Architecture:** DB 접속은 libpq 서비스 파일(`~/.pg_service.conf`)과 `~/.pgpass`로 합니다. 코드는 `IPONIC_DB_DSN` · `IFP_PG_DSN`에 `service=…` 문자열만 받고, 기본값 없이 바로 실패합니다. `ReportOrder` 응답의 `reason`은 central이 채웁니다. fleet `ReportQueue.answer`는 `NOT_READY` 거절을 `ReportTrip` 실패와 같은 다시 보내기 길로 보냅니다.

**Tech Stack:** Docker Compose(postgres:16), psycopg 3.3(libpq 18), ROS 2 Jazzy(rclpy, rosidl), pytest, bash, gitleaks(선택 설치)

**Spec:** `docs/superpowers/specs/2026-12-01-sprint5-db-guard-contract13-design.md`

> **contract 번호 (실행 뒤 정정):** 본문의 "contract 1.2"는 계획 당시 표기입니다. GitHub PR #25(stand_box)가 1.2를 먼저 써서, dev 위로 다시 올리며 **1.3**으로 바꿨습니다.

## Global Constraints

- 브랜치 `feat/sprint5-db-guard-contract13`. `tools/net/net_ds.sh`의 커밋 안 된 IP 변경은 **커밋에 넣지 않습니다**(`git add`는 파일을 하나씩 지정).
- compose 서비스 이름은 `pg` 그대로입니다. 컨테이너 이름 `db-pg-1`을 유지합니다.
- 포트 `"127.0.0.1:55432:5432"`, 비밀번호 파일 `design/db/secrets/postgres_password`(git 제외)
- 서비스 섹션: `[ifp_test]`(dbname=ifp_test, 브리지), `[ifp_test_admin]`(dbname=postgres, 시험 틀). 둘 다 `host=127.0.0.1 port=55432 user=postgres`
- 인터페이스 변경(Task 6)은 `contract.yaml` · 명세 · 통신 규칙을 **한 커밋**에 담습니다(IR-90). 커밋 메시지에 바꾼 인터페이스 이름을 적습니다.
- 사유 문자열: `NOT_READY`, `ORDER_STATE`, `OPERATOR_ABORT` (철자 그대로)
- 문서 · 주석 · 커밋 메시지는 한국어로 씁니다. 담당은 "주문·운영 관제"와 "Pode(AMR) 주행 관제"로 구분해 적습니다.
- 커밋 끝줄: `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`
- 빌드: `cd ~/iponic_ws && colcon build --symlink-install --packages-select <패키지…>`. 시험 전에 `source /opt/ros/jazzy/setup.bash && source ~/iponic_ws/install/setup.bash`, 브리지 · DB 시험은 이어서 `source ~/venv/iponic/bin/activate`

## Review Focus

1. **비밀번호 파일을 컨테이너의 postgres 사용자(uid 999)가 못 읽음:** 파일이 600이면 DB가 뜨지 않습니다. 폴더 700 + 파일 644로 두고, Task 1의 확인 단계에서 실제로 띄워 접속합니다.
2. **`service=` DSN에서 `setup_db`의 `_test` 검사:** 문자열에 `dbname`이 없어도 서비스 파일에서 이름을 찾아 검사해야 합니다. `service=ifp_admin`처럼 `_test`가 아닌 DB를 가리키면 여전히 멈춰야 합니다(Task 2 시험).
3. **DSN이 없거나 서비스 섹션이 없을 때:** 브리지 · 시험이 비밀번호를 묻거나 기본 DB로 붙지 않습니다. 설치 스크립트 이름을 담은 안내와 함께 바로 끝나야 합니다(Task 2 시험).
4. **central이 오래 SYNCING에 머묾:** `NOT_READY` 다시 보내기는 IR-40 간격(1 s → 10 s 상한)을 따르고 ERROR를 내지 않아야 합니다(Task 8 시험).
5. **다시 보내기를 기다리는 동안 더 새 보고가 옴(HELD → SHIPPED):** 기다리던 보고가 새 보고로 바뀌어야 합니다(IR-23). Task 8 시험.

---

### Task 0: 기준 결과 남기기

**Files:** 없음 (결과는 `$SCRATCH/baseline.txt`, `$SCRATCH`는 세션 임시 폴더)

- [ ] **Step 1:** 바꾸기 전 설정(옛 compose)으로 DB를 띄우고, 아래 `pytest`를 돌려 통과 · 실패 수를 적습니다.
  - `design/db/tests`, `pc/service_bridge/test`, `pc/fleet_core/test`, `pc/fleet_manager/test`, `pc/central/test`, `sim/fake_robots/test`
- [ ] **Step 2:** 가짜 로봇 시나리오 12개(`sim/fake_robots/scenarios/*.yaml`)를 하나씩 돌려 `scenario PASS` · `FAIL` 줄을 적습니다. 시나리오마다 `timeout`을 둡니다.
  - 명령: `FLEET_DOMAIN_ID=43 FLEET_LOCAL=1 source tools/net/net_ds.sh && timeout 600 ros2 launch iponic_bringup pc.launch.py use_fake:=true scenario:=<이름>`
  - `real_*` 시나리오가 가짜만으로 돌지 않으면 그 사실도 적습니다.
- [ ] **Step 3:** `bash tools/net/test_central_restart.sh "$SCRATCH/restart_base"`의 S1 ~ S5 결과를 적습니다.

완료 조건: 뒤 Task의 "이전처럼 통과"를 이 기준과 비교합니다. 이미 실패하던 것은 PR 설명에 적고, 이 PR에서 고치지 않습니다.

### Task 1: compose를 닫고 비밀번호를 파일로 (G1)

**Files:**
- Modify: `design/db/compose.yaml`
- Modify: `.gitignore` (`design/db/secrets/` 한 줄)
- Create: `tools/db/setup_db_secrets.sh`
- Create: `design/db/pg_service.conf.example`, `design/db/pgpass.example` (비밀번호 칸 비움)
- Modify: `design/db/README.md` (DB 준비 절차)

**Interfaces:**
- Produces: `~/.pg_service.conf`의 `[ifp_test]` · `[ifp_test_admin]`, `~/.pgpass` 줄 `127.0.0.1:55432:*:postgres:<비밀번호>`. 뒤 Task는 `IPONIC_DB_DSN=service=ifp_test`, `IFP_PG_DSN=service=ifp_test_admin`을 씁니다.

- [ ] **Step 1: compose 고치기.** 서비스 `pg`, `POSTGRES_PASSWORD_FILE: /run/secrets/postgres_password`, `secrets: [postgres_password]`, 포트 `"127.0.0.1:55432:5432"`, 최상위 `secrets.postgres_password.file: ./secrets/postgres_password`. 머리 주석에 설치 스크립트를 먼저 돌리라고 적습니다.
- [ ] **Step 2: 설치 스크립트 쓰기.** `tools/db/setup_db_secrets.sh`
  - `set -euo pipefail`
  - 비밀번호: `openssl rand -base64 32 | tr -dc 'A-Za-z0-9' | head -c 32`
  - 만들 것:
    - `design/db/secrets/`(700), 그 안 `postgres_password`(**644**. 컨테이너 postgres 사용자가 읽어야 함. 막는 것은 폴더 권한)
    - `~/.pgpass`에 줄 추가(600)
    - `~/.pg_service.conf`에 두 섹션 추가(600)
  - 이미 있으면 덮지 않습니다.
    - 비밀번호 파일이 있으면 그 값을 다시 씁니다.
    - `~/.pgpass`에 `127.0.0.1:55432:` 줄이 있으면 건너뜁니다.
    - `~/.pg_service.conf`에 같은 섹션이 있으면 건너뜁니다.
    - 건너뛴 것은 한 줄씩 알립니다.
  - 끝에 다음에 할 일을 출력합니다: `docker compose -f design/db/compose.yaml up -d --force-recreate`, `export IPONIC_DB_DSN=service=ifp_test IFP_PG_DSN=service=ifp_test_admin`
  - 비밀번호를 바꾸려면 세 곳을 지우고 다시 돌린다고 머리 주석에 적습니다.
- [ ] **Step 3: 확인 (Review Focus 1).**
  - `bash tools/db/setup_db_secrets.sh && docker compose -f design/db/compose.yaml up -d --force-recreate`
  - 아래 명령이 `1`을 출력해야 합니다.
    `~/venv/iponic/bin/python -c "import psycopg; print(psycopg.connect('service=ifp_test_admin').execute('select 1').fetchone()[0])"`
  - `docker port db-pg-1`이 `127.0.0.1:55432`만 보여야 합니다.
  - 스크립트를 한 번 더 돌리면 "건너뜀"만 나오고 파일이 바뀌지 않아야 합니다.
- [ ] **Step 4: README · 예시 파일 쓰기.** `design/db/README.md` 42행 근처의 `IFP_PG_DSN` 기본값 문장을 "기본값 없음, `service=ifp_test_admin`"으로 고치고 준비 순서 세 줄을 넣습니다.
- [ ] **Step 5: 커밋.** `git add design/db/compose.yaml .gitignore tools/db/setup_db_secrets.sh design/db/pg_service.conf.example design/db/pgpass.example design/db/README.md`, 메시지 `fix(db): 시험 DB 포트를 127.0.0.1로 묶고 비밀번호를 compose secrets · pg_service로 (G 1단계)`

### Task 2: 기본 DSN 지우기 (G1)

**Files:**
- Modify: `pc/service_bridge/service_bridge/core/db.py:6-18`
- Modify: `pc/service_bridge/service_bridge/tools/setup_db.py:17-25`
- Modify: `pc/service_bridge/test/conftest.py:21`, `design/db/tests/conftest.py:9`
- Test: `pc/service_bridge/test/test_db_dsn.py` (새로), `pc/service_bridge/test/test_trips.py:26-29` (그대로 통과해야 함)
- Modify: `docs/개발_규칙.md` (DB 준비 줄), `pc/service_bridge/README.md:34`

**Interfaces:**
- Produces: `dsn_from_env() -> str` (`IPONIC_DB_DSN`이 없거나 비면 `SystemExit`), `require_test_db(dsn: str) -> str` (서비스 파일도 따라감)
- Consumes: Task 1의 서비스 섹션 이름

- [ ] **Step 1: 실패하는 시험 쓰기.** `pc/service_bridge/test/test_db_dsn.py`. ROS가 필요 없고, DB에 붙지 않습니다.

```python
def test_no_dsn_stops_with_the_setup_hint(monkeypatch):
    monkeypatch.delenv("IPONIC_DB_DSN", raising=False)
    with pytest.raises(SystemExit, match="setup_db_secrets.sh"):
        dsn_from_env()

def test_empty_dsn_stops_too(monkeypatch):
    monkeypatch.setenv("IPONIC_DB_DSN", "")
    with pytest.raises(SystemExit):
        dsn_from_env()

def test_service_dsn_names_its_db_from_the_service_file(tmp_path, monkeypatch):
    f = tmp_path / "pg_service.conf"
    f.write_text("[ifp_test]\nhost=127.0.0.1\ndbname=ifp_test\n[ifp_admin]\ndbname=ifp\n")
    monkeypatch.setenv("PGSERVICEFILE", str(f))
    assert require_test_db("service=ifp_test") == "ifp_test"
    with pytest.raises(SystemExit):
        require_test_db("service=ifp_admin")      # Review Focus 2
    assert require_test_db("service=ifp_admin dbname=x_test") == "x_test"  # 문자열의 dbname이 이김

def test_unknown_service_stops(tmp_path, monkeypatch):
    monkeypatch.setenv("PGSERVICEFILE", str(tmp_path / "none.conf"))
    with pytest.raises(SystemExit):
        require_test_db("service=nope")
```

- [ ] **Step 2: 실패 확인.**
  - 실행: `cd pc/service_bridge && python -m pytest test/test_db_dsn.py -q`
  - 기대: 4건 실패(`dsn_from_env`가 기본값을 돌려주고, `require_test_db`가 서비스를 따라가지 않음)
  - 이 파일은 DB 틀 fixture를 쓰지 않습니다. 다만 `conftest.py`를 import할 때 `IFP_PG_DSN`이 필요하므로, 실행할 때 `IFP_PG_DSN=service=ifp_test_admin`을 줍니다.
- [ ] **Step 3: 구현.**
  - `db.py`: `DEFAULT_DSN`을 지웁니다. `dsn_from_env()`는 값이 없거나 비면 `SystemExit("IPONIC_DB_DSN이 없습니다. tools/db/setup_db_secrets.sh를 돌린 뒤 IPONIC_DB_DSN=service=ifp_test로 주세요")`
  - `setup_db.py`: `require_test_db`가 `conninfo_to_dict(dsn)`에 `dbname`이 없고 `service`가 있으면 서비스 파일에서 찾습니다.
    - 읽는 차례는 libpq와 같습니다: `PGSERVICEFILE` 또는 `~/.pg_service.conf`, 그다음 `PGSYSCONFDIR/pg_service.conf`
    - `configparser`로 읽고 그 섹션의 `dbname`을 씁니다.
    - 섹션이 없으면 `SystemExit`
  - 두 conftest: `DSN = os.environ.get("IFP_PG_DSN")`. 없으면 `pytest.exit("IFP_PG_DSN이 없습니다. tools/db/setup_db_secrets.sh 뒤 IFP_PG_DSN=service=ifp_test_admin", returncode=2)` (Review Focus 3)
- [ ] **Step 4: 통과 확인.**
  - `IFP_PG_DSN=service=ifp_test_admin python -m pytest pc/service_bridge/test design/db/tests -q`가 Task 0 기준과 같은 수로 통과해야 합니다.
  - `env -u IFP_PG_DSN python -m pytest pc/service_bridge/test -q`는 안내 메시지를 내고 종료 코드 2로 끝나야 합니다.
  - `IPONIC_DB_DSN=service=ifp_test python -m service_bridge.tools.setup_db`가 "ifp_test 준비됨"을 출력해야 합니다.
- [ ] **Step 5: 안내 문서.** `docs/개발_규칙.md`의 DB 준비 블록(83 · 113행 근처)과 `pc/service_bridge/README.md:34`에 설치 스크립트 한 줄과 `export` 한 줄을 넣습니다.
- [ ] **Step 6: 커밋.** 메시지 `fix(bridge): 기본 DB 주소 지우고 DSN이 없으면 바로 멈춤, setup_db는 pg_service를 따라 _test 검사 (G 1단계)`

### Task 3: 재시작 시험 스크립트를 새 DSN으로 (G1)

**Files:**
- Modify: `tools/net/test_central_restart.sh:5,15-16,61,89`

- [ ] **Step 1: 고치기.**
  - `DB_BASE=${IPONIC_TEST_DB_BASE:-service=ifp_test_admin}`, `TEST_DSN="$DB_BASE dbname=iponic_restart_test"` (libpq 접속 문자열은 뒤의 `dbname`이 이깁니다)
  - 61 · 89행의 `-e PGPASSWORD=ifp_test`를 지웁니다(컨테이너 안 소켓 접속은 비밀번호를 묻지 않음).
  - 5행 주석을 새 방식에 맞춥니다.
- [ ] **Step 2: 확인.**
  - 실행: `bash tools/net/test_central_restart.sh "$SCRATCH/restart_g1"`
  - 기대: Task 0과 같은 S줄이 통과
- [ ] **Step 3: 커밋.** 메시지 `fix(tools): central 재시작 시험이 pg_service DSN을 쓰고 비밀번호를 넘기지 않음 (G 1단계)`

### Task 4: DB 접속 안내 문서 (G1, 개발 초급자 대상)

사용자 요청(2026-12-01): `.pgpass` 설명, 계정 준비, 비밀번호 등록 · 변경, DBeaver 연결 방법을 개발 초급자가 따라 할 수 있게 씁니다.

**Files:**
- Create: `design/db/DB_접속_안내.md`
- Modify: `design/db/README.md` ("시험" 절 위에 링크 한 줄), `docs/개발_규칙.md` (DB 준비 줄 옆 링크)
- Modify: `CLAUDE.md` · `AGENTS.md` 안내판 표에 같은 줄 하나: `| DB 접속 · 비밀번호 · DBeaver | design/db/DB_접속_안내.md |` (두 파일을 같이 고침)

**Interfaces:**
- Consumes: Task 1의 스크립트 이름 · 출력 · 파일 위치, Task 2의 환경 변수(`IPONIC_DB_DSN=service=ifp_test`, `IFP_PG_DSN=service=ifp_test_admin`). 문서의 명령은 실제 스크립트와 글자 하나까지 같아야 합니다.

**문서 차례와 담을 내용** (용어는 처음 나올 때 한 줄로 풀어 씁니다. 명령은 복사해 붙일 수 있는 블록으로, 기대 출력도 함께 적습니다):

1. **무엇이 바뀌었나 (3줄):**
   - 비밀번호가 저장소에서 빠졌습니다.
   - DB는 그 PC 안에서만 접속됩니다.
   - 프로그램은 비밀번호 대신 서비스 이름(`service=ifp_test`)으로 접속합니다.
2. **용어:**
   - 서비스 파일(`~/.pg_service.conf`): 접속 주소에 이름을 붙인 것
   - `.pgpass`: 비밀번호를 적어 두는 파일. 그 PC의 내 계정만 읽음
   - 비밀번호 파일(`design/db/secrets/postgres_password`): DB 컨테이너가 처음 켜질 때 읽음
   - 세 파일의 관계를 그림 한 장(텍스트)으로 보여 줍니다: 프로그램 → 서비스 파일(주소) → `.pgpass`(비밀번호) → DB
3. **`.pgpass` 설명:**
   - 줄 형식 `호스트:포트:DB:사용자:비밀번호`와 우리 줄(`127.0.0.1:55432:*:postgres:…`)의 칸별 뜻. `*`는 모든 DB
   - 권한이 600이 아니면 libpq가 **조용히 무시**합니다. 그래서 비밀번호를 묻는다면 `ls -l ~/.pgpass`부터 봅니다.
   - 호스트를 `localhost`가 아니라 `127.0.0.1`로 맞춘 까닭(서비스 파일과 같은 표기여야 찾음)
4. **계정 준비 (처음 한 번, PC마다):**
   - 5회차 DB 계정은 `postgres` 하나입니다. 개인 · 서비스 계정은 G 2단계(#13)에서 생기며, 생기면 이 문서에 더한다고 적습니다.
   - 순서: 저장소 받기 → `bash tools/db/setup_db_secrets.sh` → DB 켜기 → `export` 두 줄을 `~/.bashrc`에 넣기 → 접속 확인 명령(Task 1 Step 3의 `select 1`)
   - 비밀번호는 PC마다 따로 만듭니다. 다른 사람에게 보내지 않습니다. 채팅 · 커밋에 붙이지 않습니다.
5. **비밀번호 보기 · 변경:**
   - 보기: `cat design/db/secrets/postgres_password` (DBeaver에 넣을 때)
   - 변경 순서:
     1. DB를 내립니다(`docker compose … down`).
     2. 비밀번호 파일과 `~/.pgpass`의 `127.0.0.1:55432:` 줄을 지웁니다.
     3. 스크립트를 다시 돌립니다.
     4. DB를 `--force-recreate`로 켭니다.
     5. `setup_db`로 시험 DB를 다시 만듭니다.
     6. DBeaver에 저장한 비밀번호를 바꿉니다.
   - 시험 DB는 tmpfs라 내리면 데이터가 사라진다는 경고를 둡니다.
   - 6회차 운영 DB(영속 볼륨)는 방법이 다르다(`ALTER ROLE`)는 한 줄을 적고, 그때 이 절을 고친다고 적습니다.
6. **DBeaver 연결:**
   - **DB가 있는 그 PC에서 (한 줄):** 새 연결 PostgreSQL, Host `127.0.0.1`, Port `55432`, Database `postgres`, Username `postgres`, Password는 비밀번호 파일 내용. 이전과 같은 비밀번호 입력 방식입니다.
   - **다른 PC에서 (새 방식이라 설명):** 포트가 `127.0.0.1`에만 열려 다른 PC에서는 이전처럼 바로 붙지 않습니다. DBeaver의 SSH 터널을 씁니다.
     - 준비: DB PC에 SSH 서버가 켜져 있어야 합니다(`sudo systemctl enable --now ssh`, 확인 `systemctl is-active ssh`). 이 PC는 2026-12-01 사용자가 켜서 22번 포트로 접속됩니다.
     - 연결 설정의 SSH 탭: Use SSH Tunnel 체크, Host = DB PC의 IP, Port 22, User = DB PC의 리눅스 계정, 인증은 비밀번호 또는 키
     - Main 탭: Host `127.0.0.1`(DB PC 쪽에서 본 주소), Port `55432`, 나머지는 위와 같음
     - "Test Connection"으로 확인합니다. 화면 이름은 DBeaver 버전마다 조금 다를 수 있다고 적습니다.
   - 저장한 비밀번호는 DBeaver 설정 폴더에 남으므로 공용 PC에서는 "Save password"를 끄라고 적습니다.
7. **문제 해결 표 (증상 → 볼 곳):**
   - `password authentication failed` → `.pgpass` 비밀번호와 비밀번호 파일이 다름, 또는 비밀번호를 바꾼 뒤 DB를 `--force-recreate` 하지 않음
   - 비밀번호를 물음 → `.pgpass` 권한 600, 호스트 표기
   - `definition of service "ifp_test" not found` → 서비스 파일 없음, 스크립트를 다시 돌림
   - `IPONIC_DB_DSN이 없습니다` → `export` 줄
   - 컨테이너가 바로 꺼짐 → `docker logs db-pg-1`. 비밀번호 파일 권한(644)과 폴더(700)
   - 다른 PC DBeaver `Connection refused` → SSH 터널 설정

- [ ] **Step 1: 문서 쓰기.** Task 1 · 2의 실제 명령 · 출력을 복사해 씁니다. 비밀번호 값은 예시로도 쓰지 않습니다(`<비밀번호>`).
- [ ] **Step 2: 따라 해 보기.** 새 셸에서 문서 4절의 명령을 차례로 붙여 넣어 `1`이 나오는지 봅니다. 5절의 변경 순서도 한 번 해 보고, 끝나면 `setup_db`와 시험이 다시 통과하는지 확인합니다. DBeaver 화면 단계는 이 세션에서 확인할 수 없으므로, PR 설명에 "사용자 확인 필요"라고 적습니다.
- [ ] **Step 3: 검토자 의견 받기 (사용자 요청 2026-12-01).** 새 에이전트 두 명에게 문서와 Task 1 · 2의 스크립트 · 코드만 주고 따로 읽게 합니다(파일은 읽기만).
  - **검토자 1 (초급 개발자 관점):** PostgreSQL · 리눅스 권한을 처음 다루는 사람이 순서대로 따라 할 수 있는지 봅니다. 모르는 용어, 빠진 단계, 결과를 확인할 수 없는 단계, 다른 PC DBeaver 절에서 막힐 곳을 적습니다.
  - **검토자 2 (정확성 관점):** 문서의 명령 · 경로 · 파일 권한 · 섹션 이름 · 환경 변수가 실제 스크립트 · 코드와 같은지 봅니다. 비밀번호 변경 순서가 실제로 맞는지(tmpfs, `--force-recreate`, `setup_db`)와 비밀번호가 새는 안내가 없는지도 봅니다.
  - 각 의견은 "위치 · 문제 · 고칠 안"으로 받습니다.
- [ ] **Step 4: 의견 반영과 기록.**
  - 의견마다 반영 · 반영 안 함(까닭)을 정해 문서를 고칩니다.
  - 문서 끝 "검토 의견 확인" 절에 날짜, 검토자 관점, 의견 요약, 처리 결과를 표로 남깁니다(로드맵의 검토 의견 절과 같은 모양).
  - 문서가 다룰 범위를 바꾸는 의견(예: 개인 계정 절차를 지금 넣자)은 반영하지 않고, 사용자에게 물을 것으로 PR 설명에 적습니다.
  - 고친 명령은 Step 2처럼 다시 따라 해 봅니다.
- [ ] **Step 5: 링크 · 안내판.** README · 개발 규칙 링크와 `CLAUDE.md` · `AGENTS.md`의 같은 줄을 넣습니다.
- [ ] **Step 6: 커밋.** `git add design/db/DB_접속_안내.md design/db/README.md docs/개발_규칙.md CLAUDE.md AGENTS.md`, 메시지 `docs(db): DB 접속 안내 — .pgpass · 계정 준비 · 비밀번호 변경 · DBeaver (G 1단계)`

### Task 5: gitleaks 설정과 커밋 전 검사 (G1)

**Files:**
- Create: `.gitleaks.toml` (`[extend] useDefault = true` + 규칙 하나: `postgres(ql)?://[^:/\s]+:[^@\s]+@` DSN 안 비밀번호)
- Create: `tools/git-hooks/pre-commit` (`gitleaks git --staged --redact --config .gitleaks.toml`. gitleaks가 없으면 경고 한 줄을 내고 통과)
- Modify: `docs/개발_규칙.md` (설치: `git config core.hooksPath tools/git-hooks`, 이력 검사 한 줄 `gitleaks git --redact --config .gitleaks.toml`)

- [ ] **Step 1: 파일 쓰기.** `allowlist`에 `docs/superpowers/` · `reports/`의 지난 기록을 넣지 않습니다. 이력 검사에서 보이는 것이 맞습니다(Q25-1 판단 재료).
- [ ] **Step 2: 확인.**
  - gitleaks가 있으면: 임시 파일에 `postgresql://postgres:abc123@localhost/x`를 쓰고 `git add` 한 뒤 훅을 직접 실행합니다. 종료 코드가 1이면 통과입니다. 확인한 뒤 임시 파일을 되돌립니다.
  - gitleaks가 없으면: 훅이 경고를 내고 0으로 끝나는 것만 확인하고, PR 설명에 "이력 검사는 사용자 설치 뒤"라고 적습니다.
- [ ] **Step 3: 커밋.** 메시지 `chore(security): gitleaks 설정과 커밋 전 검사 훅 (G 1단계)`

### Task 6: contract 1.2 (`ReportOrder.reason`, `OPERATOR_ABORT`)

**Files:**
- Modify: `interfaces/fleet_interfaces/srv/ReportOrder.srv` (응답)
- Modify: `interfaces/fleet_interfaces/action/FillBasket.action` (result 상수)
- Modify: `interfaces/fleet_interfaces/contract.yaml` (`version: 1.2`, 이력, `reason_codes.operator_abort`)
- Modify: `docs/설계/인터페이스_명세.md` (머리 기준 버전, 81 · 91행 사유 표, 147행 근처, `ReportOrder` 응답, 559행 근처 `FillBasket` 사유, 변경 이력)
- Modify: `docs/설계/통신_규칙.md` IR-70 (119행)
- Test: `pc/fleet_core/test/test_contract.py:110-112,171-177`

**Interfaces:**
- Produces:
  - `ReportOrder.Response.reason: string`, 상수 `ReportOrder.Response.REASON_NOT_READY == "NOT_READY"` · `REASON_ORDER_STATE == "ORDER_STATE"`
  - `FillBasket.Result.REASON_OPERATOR_ABORT == "OPERATOR_ABORT"`
  - 계약 `reason_codes["operator_abort"] == ["OPERATOR_ABORT"]`

- [ ] **Step 1: 시험 고치기.**
  - `test_the_contract_is_version_1_1` → `..._1_2`, 기대값 `1.2`
  - `test_reason_code_table_has_the_spec_codes`: 기대 집합에 `"OPERATOR_ABORT"`, `len(codes) == 35`
  - 새 시험 `test_report_order_answer_has_a_reason`: srv 파일의 응답 구역(`---` 뒤)에 `string reason`, `REASON_NOT_READY`, `REASON_ORDER_STATE`가 있는지 봅니다.
- [ ] **Step 2: 실패 확인.**
  - 실행: `PYTHONPATH=pc/fleet_core python -m pytest pc/fleet_core/test/test_contract.py -q`
  - 기대: 3건 실패
- [ ] **Step 3: 인터페이스와 문서 고치기.**
  - srv 응답:
    ```
    string REASON_NOT_READY="NOT_READY"     # central 준비 중(RUNNING 전). fleet이 다시 보냄
    string REASON_ORDER_STATE="ORDER_STATE" # 끝 상태도 HELD도 아님. 다시 보내지 않음
    bool accepted
    string reason                           # accepted=false일 때만
    ```
  - `FillBasket`: 기존 상수 아래에 `REASON_OPERATOR_ABORT`와 주석(D-05 개발자 강제 종료. 담은 것 ≥ 1 → 일부 출고, 0 → 취소. 처리는 B-1)
  - `contract.yaml`: 이력 줄 `1.2 (2026-12-01): ReportOrder 응답 reason(NOT_READY · ORDER_STATE, D-01), FillBasket 사유 OPERATOR_ABORT(D-05 · D-05c) — central · fleet · Phody 다시 빌드`, 사유 표 `operator_abort: [OPERATOR_ABORT]  # FillBasket 결과 · PARTIAL · CANCELLED 보고 사유(개발자 강제 종료)`
  - 명세 · IR-70: 147행 문구는 이제 사실이 되므로 "응답 `reason`"만 덧붙입니다. IR-70에 "fleet도 `ReportOrder`의 `NOT_READY`를 실패로 세지 않고 다시 보낸다(D-01)"를 더합니다.
- [ ] **Step 4: 빌드 · 통과 확인.**
  - 빌드: `cd ~/iponic_ws && colcon build --symlink-install --packages-select fleet_interfaces fleet_core fleet_manager central fake_robots`
  - 통과해야 할 것: `test_contract.py`, `python scripts/check_interfaces.py --mode fake`
- [ ] **Step 5: 커밋 (한 커밋, IR-90).** 메시지 `feat(interfaces): contract 1.2 — ReportOrder 응답 reason, FillBasket OPERATOR_ABORT`. 본문에 바꾼 인터페이스 이름 `/central/report_order(ReportOrder)` · `FillBasket`을 적습니다.

### Task 7: central과 가짜 central이 거절 사유를 답함 (F-1)

**Files:**
- Modify: `pc/central/central/central_node.py:76-100` (`_report`)
- Modify: `sim/fake_robots/fake_robots/fake_central_node.py:166-176` (`_report`)
- Test: `pc/central/test/test_central_node.py:270-291,119-149`, `sim/fake_robots/test/test_ros_central.py`

**Interfaces:**
- Consumes: Task 6의 `ReportOrder.Response.REASON_*`

- [ ] **Step 1: 시험 고치기.**
  - `test_submit_before_running_is_not_ready`: `ReportOrder` 답이 `(False, "NOT_READY")`
  - `test_report_with_non_final_status_is_rejected_and_warned`: 답이 `(False, "ORDER_STATE")`
  - `test_submit_sums_same_kind_and_report_removes`: 받아들인 답의 `reason == ""`
  - `test_ros_central.py`: 가짜 central에 끝 상태가 아닌 보고 → `ORDER_STATE`. 모르는 건 → `NOT_FOUND`(가짜는 지금처럼 거절하되 사유를 붙임)
- [ ] **Step 2: 실패 확인.** `python -m pytest pc/central/test/test_central_node.py sim/fake_robots/test/test_ros_central.py -q`
- [ ] **Step 3: 구현.** central은 RUNNING 전에 `REASON_NOT_READY`를 싣고 "fleet이 다시 보낸다" 주석을 그대로 둡니다. `board.report`가 False면 `REASON_ORDER_STATE`. 가짜 central도 같은 값을 쓰고, 모르는 건은 `NOT_FOUND`.
- [ ] **Step 4: 통과 확인.** 같은 명령이 모두 통과해야 합니다.
- [ ] **Step 5: 커밋.** 메시지 `feat(central): ReportOrder 거절에 사유 NOT_READY · ORDER_STATE (D-01)`

### Task 8: fleet이 NOT_READY만 다시 보냄 (F-1)

**Files:**
- Modify: `pc/fleet_manager/fleet_manager/report_queue.py:27-31,139-166`
- Modify: `pc/fleet_manager/fleet_manager/adapters.py:308-309`
- Modify: `pc/fleet_manager/fleet_manager/fleet_manager_node.py:775-800` (`_report_answered`)
- Modify: `pc/service_bridge/service_bridge/tools/fake_fleet.py` (거절 로그에 `reason`)
- Test: `pc/fleet_manager/test/test_report_queue.py`, `test_report_flush.py`, `test_adapters.py:354`

**Interfaces:**
- Consumes: Task 6 · 7
- Produces:
  - `ReportQueue.answer(key: int, now: float, accepted: bool | None, epoch: int = 0, reason: str = "") -> ReportOrderCmd | None`
  - `report_queue.NOT_READY = "NOT_READY"` (값만. ROS를 import하지 않는 원칙)
  - `adapters.report_answer(response) -> tuple[bool, str]`. `report_accepted`를 대신합니다.

- [ ] **Step 1: 실패하는 시험 쓰기.**
  - `test_report_queue.py`:
    ```python
    def test_central_not_ready_is_retried_like_no_answer():
        # ORDER 하나를 보내 o를 받은 뒤
        assert q.answer(o.key, 1.5, False, reason="NOT_READY") is None
        assert q.due(2.4, READY) == []          # 첫 간격 1 s (rand 0.5 → 배수 1.0)
        [again] = q.due(2.5, READY)
        assert (again.kind, again.payload) == (ORDER, cmd)

    def test_not_ready_backs_off_to_the_cap():   # Review Focus 4
        # NOT_READY를 다섯 번 받으면 간격이 1, 2, 4, 8, 10 s

    def test_a_newer_report_replaces_one_waiting_after_not_ready():  # Review Focus 5
        # HELD ORDER가 NOT_READY로 기다리는 동안 SHIPPED ReportOrderCmd를 add
        # → 다음 ORDER 보내기의 payload는 SHIPPED (ReportTrip을 먼저 거침)

    def test_other_central_refusals_are_still_returned():
        assert q.answer(o.key, 1.5, False, reason="ORDER_STATE") == cmd
        assert q.due(60.0, READY) == []
    ```
    기존 `test_central_refusal_is_returned_and_not_retried`(`reason` 없음)는 그대로 둡니다. 빈 사유도 거절로 돌려줍니다.
  - `test_report_flush.py`:
    - `test_a_not_ready_order_report_is_sent_again_without_an_event`: `ReportOrder.Response(accepted=False, reason="NOT_READY")` → `node.events == []`. 1 s 뒤 `_flush_reports`에서 `ORDER` 요청이 2개, 두 번째에 `accepted=True` → 이벤트 없음, `_pending == {}`
    - 기존 `test_a_refused_order_report_raises_the_event`는 `reason="ORDER_STATE"`로 바꿉니다.
  - `test_adapters.py:354`: `report_answer(ReportOrder.Response(accepted=a, reason=r)) == (a, r)`
- [ ] **Step 2: 실패 확인.** `python -m pytest pc/fleet_manager/test/test_report_queue.py pc/fleet_manager/test/test_report_flush.py pc/fleet_manager/test/test_adapters.py -q`
- [ ] **Step 3: 구현.**
  - `answer`: `kind == ORDER and accepted is False and reason == NOT_READY`이면 `self._fail(request, now)` 후 `None`. 이 검사는 `accepted is None or (accepted is False and kind != ORDER)` 분기와 같은 자리에 둡니다.
  - docstring의 "ReportOrder의 accepted=false는 다시 보내지 않고" 문장을 "`NOT_READY`만 다시 보내고 그 밖의 거절은 …"으로 고칩니다.
  - `_report_answered`: ORDER 답은 `adapters.report_answer`로 `(accepted, reason)`을 받아 `answer(..., reason=reason)`으로 넘깁니다. `ORDER_REPORT_REFUSED` 문구에 `reason=<값>`을 넣습니다.
  - `fake_fleet.py`: `_call_until_accepted`의 거절 로그에 `response.reason`을 덧붙입니다(동작은 그대로).
- [ ] **Step 4: 통과 확인.** `python -m pytest pc/fleet_manager/test -q`가 Task 0 기준 + 새 시험으로 모두 통과해야 합니다.
- [ ] **Step 5: 커밋.** 메시지 `feat(fleet): central이 ReportOrder를 NOT_READY로 거절하면 다시 보냄, 그 밖의 거절은 지금처럼 ERROR (D-01)`

### Task 9: 전체 확인과 PR 준비

**Files:**
- Modify: `docs/superpowers/specs/2026-12-01-sprint5-db-guard-contract13-design.md` (상태 "구현됨", 구현 중 바뀐 점이 있으면 한 줄)

- [ ] **Step 1: 전체 `pytest`.** Task 0의 여섯 폴더가 새 DSN(`IFP_PG_DSN=service=ifp_test_admin`)으로 기준 이상 통과해야 합니다.
- [ ] **Step 2: 가짜 로봇 시나리오 12개.** Task 0과 같은 방법으로 돌려, 기준에서 PASS였던 것이 모두 PASS여야 합니다.
- [ ] **Step 3: 재시작 시험.** `bash tools/net/test_central_restart.sh "$SCRATCH/restart_final"`
- [ ] **Step 4: 비밀번호 검색.** `git grep -n "ifp_test@\|PASSWORD: ifp_test\|PGPASSWORD=ifp_test" -- ':!docs/superpowers' ':!reports'` 결과가 비어야 합니다.
- [ ] **Step 5: 커밋.** 설계 문서 상태만 고쳐 커밋합니다. PR 본문 초안(담은 결정 G 1단계 · D-01 · D-05/D-05c contract 부분, 고친 문서, Task 0 대비 시험 결과, gitleaks 이력 검사 여부)은 사용자에게 보여 주고, push · PR은 사용자 확인 뒤에 합니다.
