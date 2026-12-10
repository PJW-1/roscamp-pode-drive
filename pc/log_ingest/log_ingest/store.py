"""DB 넣기 (CL-12). 요청 하나 = 트랜잭션 하나.

줄마다 SAVEPOINT를 열어 값 오류(SQLSTATE 22 · 23)만 그 줄에서 되돌리고,
그 밖의 DB 오류는 요청 전체를 되돌려 StoreUnavailable로 올린다(서버는 503).
결과는 커밋이 끝난 뒤에만 돌려준다.
"""
import logging
from dataclasses import dataclass, field

import psycopg
import psycopg_pool

from .lines import FIELDS

log = logging.getLogger(__name__)

_SQL = ("INSERT INTO comm_log (" + ", ".join(FIELDS) + ", sender) VALUES ("
        + ", ".join(["%s"] * (len(FIELDS) + 1)) + ") ON CONFLICT DO NOTHING RETURNING 1")


class StoreUnavailable(Exception):
    """줄 탓이 아닌 DB 오류 · 연결 실패. 요청 전체가 저장되지 않았다."""


@dataclass
class InsertResult:
    inserted: list[int] = field(default_factory=list)
    duplicate: list[int] = field(default_factory=list)
    rejected: list[tuple[int, str]] = field(default_factory=list)


class Store:
    def __init__(self, conninfo: str, max_size: int = 4):
        # open=True여도 연결을 기다리지 않는다. DB가 꺼져 있어도 만들어진다
        self._pool = psycopg_pool.ConnectionPool(
            conninfo, min_size=1, max_size=max_size, open=True, timeout=5,
            check=psycopg_pool.ConnectionPool.check_connection)

    def insert(self, rows: list[dict], sender: str) -> InsertResult:
        res = InsertResult()
        try:
            with self._pool.connection() as conn:
                with conn.transaction():
                    for i, row in enumerate(rows):
                        params = [row[f] for f in FIELDS] + [sender]
                        try:
                            with conn.transaction():  # 줄마다 SAVEPOINT
                                got = conn.execute(_SQL, params).fetchone()
                        except (psycopg.errors.DataError, psycopg.errors.IntegrityError) as e:
                            res.rejected.append((i, f"db:{e.sqlstate}"))
                            continue
                        (res.inserted if got else res.duplicate).append(i)
        except (psycopg.Error, psycopg_pool.PoolTimeout) as e:
            # 연결 문자열 · 비밀번호가 새지 않게 오류 종류만 적는다
            raise StoreUnavailable(f"DB 넣기 실패: {type(e).__name__}") from e
        return res

    def ping(self) -> bool:
        try:
            with self._pool.connection(timeout=2) as conn:
                conn.execute("SELECT 1")
            return True
        except Exception:
            return False

    def close(self) -> None:
        self._pool.close()
