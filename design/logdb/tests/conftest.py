"""로그 DB 시험 틀: 시험마다 lr_<uuid8> DB를 새로 만들고 log_db.sql을 적용한다."""
import os
import pathlib
import sys
import uuid

import psycopg
import pytest

DSN = os.environ.get("IFP_LOGDB_ADMIN_DSN")
if not DSN:
    # conftest를 읽는 중이라 pytest.exit는 종료 코드 4가 됨. 안내만 찍고 코드 2로 끝낸다
    sys.stderr.write("IFP_LOGDB_ADMIN_DSN이 없습니다. tools/db/setup_logdb_secrets.sh 뒤 "
                     "IFP_LOGDB_ADMIN_DSN=service=ifp_log_admin\n")
    raise SystemExit(2)
SQL_FILE = pathlib.Path(__file__).resolve().parents[1] / "log_db.sql"


def dsn_of(dbname: str) -> str:
    return psycopg.conninfo.make_conninfo(DSN, dbname=dbname)


@pytest.fixture
def log_db():
    """log_db.sql을 적용한 새 DB의 DSN을 준다. 끝나면 DB를 지운다."""
    name = f"lr_{uuid.uuid4().hex[:8]}"
    with psycopg.connect(DSN, autocommit=True) as c:
        c.execute(f"CREATE DATABASE {name}")
    try:
        with psycopg.connect(dsn_of(name), autocommit=True) as c:
            c.execute(SQL_FILE.read_text(encoding="utf-8"))
        yield dsn_of(name)
    finally:
        with psycopg.connect(DSN, autocommit=True) as c:
            c.execute(f"DROP DATABASE IF EXISTS {name} WITH (FORCE)")
