"""쓰기 스레드: 대기열(RowBuffer)에서 묶음으로 꺼내 topic_log에 쓴다.

- ROS 콜백과는 RowBuffer로만 만난다(IR-31). 이 스레드가 DB를 기다려도 콜백은 막히지 않는다.
- DB가 끊기면 꺼낸 묶음을 들고 다시 붙기를 기다린다. 붙으면 그 묶음부터 쓰고 GAP 한 줄을 남긴다.
- 값 문제로 묶음이 실패하면 한 줄씩 다시 넣고, 실패한 줄은 버리며 BAD_ROW를 남긴다.
- log_writer는 INSERT만 할 수 있으므로 RETURNING이나 되읽기를 하지 않는다.
- 끊겨 있는 동안은 still_down_log_s(기본 60초)마다 WARN 한 줄(끊긴 지 얼마 · 들고 있는 줄 · 버린 수).
- 어떤 예외도 프로세스를 죽이지 않는다.
"""
import datetime as dt
import logging
import threading
import time
import uuid

import psycopg
from psycopg.conninfo import conninfo_to_dict
from psycopg.types.json import Jsonb

from .buffer import Row, RowBuffer

FLUSH_S = 0.5
BATCH = 500
RETRY_S = (1.0, 2.0, 5.0)  # 다시 붙기 간격(마지막 값 반복)
DROP_EVERY_S = 10.0
ERROR_TEXT_MAX = 200
UNEXPECTED_LOG_EVERY_S = 10.0
STILL_DOWN_LOG_S = 60.0  # 끊겨 있는 동안 WARN을 다시 남기는 간격
# 500줄 묶음 + TimescaleDB 청크 만들기가 5초를 넘을 수 있어 15초(계획의 5000ms에서 올림)
STATEMENT_TIMEOUT_MS = 15000
CANCEL_ROW_TRIES = 3  # 한 줄씩 넣을 때 같은 줄이 연속으로 취소되면 이 횟수 뒤 BAD_ROW
HELD_TRIES = 3  # 같은 묶음을 묶어서 다시 보내는 횟수 한도, 넘으면 한 줄씩
_LOST_SQLSTATES = ("57P01", "57P02", "57P03", "57P04", "57P05")  # 서버 종료 · 재시작 등
# 다시 붙기로 풀리지 않는 접속 실패: 사람이 고쳐야 함(멈추지는 않고 계속 다시 시도)
_CONNECT_CAUSES = {
    "28P01": ("비밀번호가 틀렸습니다(~/.pgpass · tools/db/setup_logdb_secrets.sh 확인)",
              "password authentication failed"),
    "3D000": ("DB가 없습니다(DSN의 dbname · 로그 DB 볼륨 확인)", "does not exist"),
}

_EPOCH = dt.datetime(1970, 1, 1, tzinfo=dt.timezone.utc)

_INSERT_TOPIC = (
    "INSERT INTO topic_log (ts, ts_source, recv_ts, topic, key, type, system_mode, run_id, data) "
    "VALUES (%s, %s, %s, %s, %s, %s, %s, %s, %s)"
)
_INSERT_RECORDER = (
    "INSERT INTO recorder_log (run_id, kind, since, until, dropped, detail) "
    "VALUES (%s, %s, %s, %s, %s, %s)"
)


def ns_to_dt(ns: int) -> dt.datetime:
    """ns → UTC datetime(마이크로초까지, 그 아래는 버림)."""
    return _EPOCH + dt.timedelta(microseconds=ns // 1000)


def _now() -> dt.datetime:
    return dt.datetime.now(dt.timezone.utc)


def _add_counts(acc: dict[str, int], more: dict[str, int]) -> None:
    for k, v in more.items():
        acc[k] = acc.get(k, 0) + v


class _Lost(Exception):
    """연결이 끊겼다(다시 붙어야 함)."""


class _Transient(Exception):
    """연결은 살아 있으나 잠깐 못 씀(문장 시간 초과 57014). 들고 있다가 기다려 다시 쓴다."""


class LogWriter(threading.Thread):
    def __init__(self, dsn: str, buffer: RowBuffer, run_id: uuid.UUID, *, config_summary: dict,
                 flush_s: float = FLUSH_S, batch: int = BATCH, retry_s=RETRY_S,
                 still_down_log_s: float = STILL_DOWN_LOG_S,
                 log=logging.getLogger("log_recorder")):
        super().__init__(name="log_writer", daemon=True)
        # 잘못된 DSN은 스레드를 띄우기 전에 여기서 알린다(psycopg.ProgrammingError)
        opts = conninfo_to_dict(dsn).get("options") or ""
        self._dsn = dsn
        self._options = f"{opts} -c statement_timeout={STATEMENT_TIMEOUT_MS}".strip()
        self._buf = buffer
        self.run_id = run_id
        self._summary = config_summary
        self._flush_s = flush_s
        self._batch = batch
        self._retry_s = tuple(retry_s) or RETRY_S
        self._still_down_log_s = still_down_log_s
        self._log = log

        self._stop_ev = threading.Event()
        self._stop_deadline = float("inf")
        self._conn: psycopg.Connection | None = None
        self._started_at: dt.datetime | None = None
        self._start_written = False
        self._held: list[Row] = []          # 끊김 때문에 아직 못 쓴 묶음
        self._gap_since: dt.datetime | None = None
        self._gap_dropped: dict[str, int] = {}
        self._gap_merged: dict[str, int] = {}
        self._last_down_log = float("-inf")  # 끊긴 동안 마지막 WARN 시각(monotonic)
        self._drop_acc: dict[str, int] = {}
        self._drop_since: dt.datetime | None = None
        self._merge_acc: dict[str, int] = {}  # 지난 DROP 줄(또는 시작) 이후 한 칸에 합친 수
        self._last_drop_mono = float("-inf")
        self._retry_i = 0
        self._held_tries = 0
        self._cancel_row: Row | None = None
        self._cancel_n = 0
        self._last_unexpected: tuple[str, float] | None = None

    # ── 밖에서 부르는 것 ──────────────────────────────────────────
    @property
    def connected(self) -> bool:
        c = self._conn
        return c is not None and not c.closed and not c.broken

    def stop(self, timeout_s: float = 2.0) -> None:
        """남은 줄을 쓰고 STOP 한 줄을 남긴다. 시간을 넘기면 기다리지 않고 돌아온다."""
        self._stop_deadline = time.monotonic() + timeout_s
        self._stop_ev.set()
        self._buf.wake()
        if self.is_alive():
            self.join(timeout_s)

    # ── 스레드 본체 ──────────────────────────────────────────────
    def run(self) -> None:
        self._started_at = _now()
        try:
            while not self._stop_ev.is_set():
                try:
                    if not self.connected:
                        if not self._connect():
                            self._log_still_down()
                            self._stop_ev.wait(self._next_retry())
                            continue
                    self._cycle()
                except _Lost:
                    self._mark_lost()
                    self._stop_ev.wait(self._next_retry())  # 쓰자마자 끊기는 서버에 헛돌지 않게
                except _Transient:
                    self._log_unexpected(RuntimeError("로그 DB 문장 시간 초과, 기다렸다 다시 씁니다"))
                    self._stop_ev.wait(self._next_retry())
                except Exception as e:  # 무엇이든 스레드를 죽이지 않는다
                    self._log_unexpected(e)
                    self._mark_lost()
                    self._stop_ev.wait(self._next_retry())  # 같은 오류로 헛돌지 않게
            self._finish()
        except Exception:
            self._log.exception("로그 쓰기 스레드 마무리 중 오류")
        finally:
            self._close()

    def _log_unexpected(self, e: BaseException) -> None:
        """같은 오류는 10초에 한 번만 남긴다."""
        key = f"{type(e).__name__}: {e}"
        mono = time.monotonic()
        last = self._last_unexpected
        if last is None or last[0] != key or mono - last[1] >= UNEXPECTED_LOG_EVERY_S:
            self._log.error("로그 쓰기 중 예상 밖 오류, 연결을 다시 엽니다", exc_info=e)
            self._last_unexpected = (key, mono)

    def _cycle(self) -> None:
        if self._held:
            self._write_rows(self._held)
        self._buf.wait(self._flush_s, self._batch)
        if self._stop_ev.is_set():
            return
        rows = self._buf.take(self._batch)
        if rows:
            self._write_rows(rows)
        self._handle_counts()

    def _finish(self) -> None:
        """멈출 때: 붙어 있으면 남은 줄을 시간 안에서 쓰고 STOP을 남긴다."""
        if not self.connected:
            if self._buf.pending() or self._held:
                self._log.warning("로그 DB에 닿지 않아 남은 %d줄을 쓰지 못하고 멈춥니다",
                                  self._buf.pending() + len(self._held))
            return
        try:
            if self._held:
                self._write_rows(self._held)
            while time.monotonic() < self._stop_deadline:
                rows = self._buf.take(self._batch)
                if not rows:
                    break
                self._write_rows(rows)
            self._handle_counts(force=True)
            left = self._buf.pending()
            self._insert_recorder("STOP", since=self._started_at, until=_now(),
                                  detail={"left": left})
        except (_Lost, _Transient):
            self._log.warning("멈추는 중 로그 DB 연결이 끊겨 남은 줄과 STOP을 쓰지 못했습니다")

    # ── 연결 ────────────────────────────────────────────────────
    def _connect(self) -> bool:
        try:
            self._conn = psycopg.connect(self._dsn, connect_timeout=2, autocommit=False,
                                         options=self._options)
        except Exception as e:
            self._conn = None
            if self._gap_since is None:
                self._gap_since = self._started_at if not self._start_written else _now()
                self._last_down_log = time.monotonic()
                cause = self._connect_cause(e)
                self._log.warning("로그 DB에 붙지 못했습니다(다시 시도합니다)%s: %s",
                                  f" - {cause}" if cause else "",
                                  str(e).strip()[:ERROR_TEXT_MAX])
            return False
        try:
            self._on_connected()
        except _Lost:
            self._mark_lost()
            return False
        except _Transient:
            self._close()  # 끊긴 구간 · START는 그대로 두고 다시 붙을 때 다시 쓴다
            return False
        return True

    def _on_connected(self) -> None:
        """붙은 직후: (처음이면) START → 들고 있던 묶음 → (끊겼었다면) GAP."""
        if not self._start_written:
            self._insert_recorder("START", detail=self._summary)
            self._start_written = True
        if self._held:
            self._write_rows(self._held)
        if self._gap_since is not None:
            until = _now()
            dropped, merged = self._buf.take_counts()
            _add_counts(self._gap_dropped, dropped)
            _add_counts(self._gap_dropped, self._drop_acc)
            self._drop_acc, self._drop_since = {}, None  # 합친 즉시 비워 두 번 세지 않게
            _add_counts(self._gap_merged, merged)
            total = sum(self._gap_dropped.values())
            self._insert_recorder(
                "GAP", since=self._gap_since, until=until, dropped=total,
                detail={"dropped": self._gap_dropped, "merged": self._gap_merged})
            self._log.info("로그 DB에 다시 붙었습니다(끊긴 동안 버린 줄 %d)", total)
            self._gap_since = None
            self._gap_dropped, self._gap_merged = {}, {}

    @staticmethod
    def _connect_cause(e: BaseException) -> str | None:
        """접속 실패가 비밀번호(28P01) · DB 없음(3D000)이면 그 이유.

        libpq는 접속 단계 오류에 SQLSTATE를 주지 않는 일이 많아(psycopg 3.3에서 None)
        SQLSTATE가 없으면 서버 문장으로 가른다.
        """
        code = getattr(e, "sqlstate", None)
        text = str(e)
        for state, (cause, needle) in _CONNECT_CAUSES.items():
            if code == state or (code is None and needle in text
                                 and (state != "3D000" or "database" in text)):
                return f"{state} {cause}"
        return None

    def _log_still_down(self) -> None:
        """끊겨 있는 동안 still_down_log_s마다 WARN 한 줄: 끊긴 지 얼마, 들고 있는 줄, 버린 수."""
        mono = time.monotonic()
        if self._gap_since is None or mono - self._last_down_log < self._still_down_log_s:
            return
        self._last_down_log = mono
        dropped, merged = self._buf.take_counts()  # 다시 붙을 때 GAP에 그대로 들어간다
        _add_counts(self._gap_dropped, dropped)
        _add_counts(self._gap_merged, merged)
        down_s = (_now() - self._gap_since).total_seconds()
        self._log.warning(
            "로그 DB에 아직 붙지 못했습니다: 끊긴 지 %.0f초, 들고 있는 줄 %d, 그동안 버린 줄 %d",
            down_s, self._buf.pending() + len(self._held),
            sum(self._gap_dropped.values()) + sum(self._drop_acc.values()))

    def _mark_lost(self) -> None:
        if self._gap_since is None:
            self._last_down_log = time.monotonic()
            self._gap_since = _now()
            self._log.warning("로그 DB 연결이 끊겼습니다(다시 붙을 때까지 들고 있습니다)")
        self._close()

    def _close(self) -> None:
        c, self._conn = self._conn, None
        if c is not None:
            try:
                c.close()
            except Exception:
                pass

    def _next_retry(self) -> float:
        s = self._retry_s[min(self._retry_i, len(self._retry_s) - 1)]
        self._retry_i += 1
        return s

    def _is_lost(self, e: BaseException) -> bool:
        """연결 끊김인가. 아니면 값 문제로 보고 한 줄씩 다시 넣는다.

        psycopg는 QueryCanceled(57014) · ProgramLimitExceeded(54xxx)도 OperationalError로
        묶으므로 타입만 보지 않고 SQLSTATE를 본다: 08xxx(연결) · 57P0x(서버 종료 등),
        또는 SQLSTATE 없는 OperationalError/InterfaceError(클라이언트 쪽 연결 오류).
        """
        c = self._conn
        if c is None or c.closed or c.broken:
            return True
        if isinstance(e, (psycopg.OperationalError, psycopg.InterfaceError)):
            code = e.sqlstate
            if code is None:
                return True
            return code.startswith("08") or code in _LOST_SQLSTATES
        return False

    @staticmethod
    def _is_transient(e: BaseException) -> bool:
        """문장 시간 초과(57014). 값과 상관없으므로 줄을 버리지 않는다."""
        return getattr(e, "sqlstate", None) == "57014"

    def _commit(self) -> None:
        self._conn.commit()
        self._retry_i = 0  # 실제로 써졌을 때만 다시 붙기 간격을 처음으로

    def _rollback_quiet(self) -> None:
        try:
            self._conn.rollback()
        except Exception:
            pass

    def _rollback(self) -> None:
        try:
            self._conn.rollback()
        except Exception as e:
            raise _Lost() from e

    # ── 쓰기 ────────────────────────────────────────────────────
    def _params(self, r: Row) -> tuple:
        return (ns_to_dt(r.ts_ns), r.ts_source, ns_to_dt(r.recv_ns), r.topic, r.key, r.type,
                r.system_mode, self.run_id, Jsonb(r.data))

    def _write_rows(self, rows: list[Row]) -> None:
        """묶음을 쓴다. 끊기면 _Lost를 내고 못 쓴 줄은 self._held에 남는다."""
        if rows is self._held:
            self._held_tries += 1
        else:
            self._held, self._held_tries = rows, 1
        if self._held_tries <= HELD_TRIES:
            try:
                with self._conn.cursor() as cur:
                    cur.executemany(_INSERT_TOPIC, [self._params(r) for r in rows])
                self._commit()
                self._held, self._held_tries = [], 0
                return
            except Exception as e:
                if self._is_lost(e):
                    raise _Lost() from e
                if self._is_transient(e):
                    self._rollback_quiet()
                    self._held_tries -= 1  # 취소는 값 문제가 아니므로 한 줄씩 넘어가기에 세지 않음
                    raise _Transient() from e
            # 값 문제: 묶음을 되돌리고 한 줄씩 다시 넣는다(한 번만)
            self._rollback()
        elif self._held_tries == HELD_TRIES + 1:
            self._log.warning("같은 묶음(%d줄)을 %d번 보내지 못해 한 줄씩 넣습니다",
                              len(rows), HELD_TRIES)
        rest = list(rows)
        while rest:
            r = rest[0]
            try:
                self._conn.execute(_INSERT_TOPIC, self._params(r))
                self._commit()
                self._cancel_row, self._cancel_n = None, 0
            except Exception as e:
                if self._is_lost(e):
                    self._held = rest
                    raise _Lost() from e
                if self._is_transient(e):
                    self._rollback_quiet()
                    self._held = rest
                    self._cancel_n = self._cancel_n + 1 if self._cancel_row is r else 1
                    self._cancel_row = r
                    if self._cancel_n < CANCEL_ROW_TRIES:
                        raise _Transient() from e
                    # 같은 줄이 계속 취소되면 그 줄 하나가 모두를 막지 않게 버린다
                    self._cancel_row, self._cancel_n = None, 0
                else:
                    self._rollback()
                self._bad_row(r, e)
            rest.pop(0)
            self._held = rest
        self._held, self._held_tries = [], 0

    def _bad_row(self, r: Row, e: BaseException) -> None:
        msg = str(e).strip()[:ERROR_TEXT_MAX]
        self._log.warning("로그 한 줄을 버립니다(%s): %s", r.topic, msg)
        self._insert_recorder("BAD_ROW", detail={"topic": r.topic, "error": msg})

    def _insert_recorder(self, kind: str, *, since=None, until=None, dropped: int = 0,
                         detail=None) -> None:
        try:
            self._conn.execute(_INSERT_RECORDER, (
                self.run_id, kind, since, until, dropped,
                Jsonb(detail) if detail is not None else None))
            self._commit()
        except Exception as e:
            if self._is_lost(e):
                raise _Lost() from e
            if self._is_transient(e):
                self._rollback_quiet()
                raise _Transient() from e
            # 기록 줄은 놓쳐도 되돌아가며 다시 시도하지 않는다(끝없는 반복 막기)
            self._rollback()
            self._log.error("recorder_log %s 기록 실패: %s", kind, str(e).strip()[:ERROR_TEXT_MAX])

    def _handle_counts(self, force: bool = False) -> None:
        """붙어 있는 동안 버린 수: 10초에 한 번 DROP 한 줄 + WARN.

        한 칸에 합친 수(merged, 같은 값의 1초 주기 줄)는 버린 줄이 아니므로 그것만으로는
        DROP 줄을 만들지 않고, DROP 줄을 쓸 때 detail.merged에 지난 DROP 이후 합계를 함께 넣는다.
        """
        dropped, merged = self._buf.take_counts()
        _add_counts(self._merge_acc, merged)
        if dropped:
            if self._drop_since is None:
                self._drop_since = _now()
            _add_counts(self._drop_acc, dropped)
        if not self._drop_acc:
            return
        mono = time.monotonic()
        if not force and mono - self._last_drop_mono < DROP_EVERY_S:
            return
        total = sum(self._drop_acc.values())
        self._log.warning("로그 대기열이 넘쳐 %d줄을 버렸습니다: %s (합친 줄: %s)",
                          total, self._drop_acc, self._merge_acc)
        self._insert_recorder("DROP", since=self._drop_since, until=_now(), dropped=total,
                              detail={"dropped": self._drop_acc, "merged": self._merge_acc})
        self._last_drop_mono = mono
        self._drop_acc, self._drop_since, self._merge_acc = {}, None, {}
