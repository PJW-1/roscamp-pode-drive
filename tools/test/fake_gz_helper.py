"""사람 모형 판 시험용 가짜 gz 도우미(도우미 프로세스 안에서 돈다)."""
import time


def hold(conn, hold_s):
    """요청마다 hold_s 동안 붙잡았다가 성공으로 답한다."""
    from gz.msgs10.boolean_pb2 import Boolean
    while True:
        job = conn.recv()
        if job is None:
            return
        time.sleep(hold_s)
        conn.send((True, Boolean(data=True).SerializeToString()))


def mute(conn):
    """요청을 받고 답하지 않는다(멈춘 도우미)."""
    while True:
        if conn.recv() is None:
            return
        time.sleep(3600)


def die(conn):
    """요청을 받자마자 죽는다."""
    import os
    conn.recv()
    os._exit(3)
