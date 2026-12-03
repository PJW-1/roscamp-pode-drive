"""작업 모드 (로드맵 #9): DB 현재 값 run_state."""


def test_seed_sets_run(conn, seeded):
    """seed는 처음 값 PAUSE를 RUN으로 바꾼다 (시험 DB는 바로 일하는 상태)."""
    assert conn.execute("select run_mode from run_state").fetchone()[0] == "RUN"
