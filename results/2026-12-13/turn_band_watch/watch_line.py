#!/usr/bin/env python3
"""보기 판: 구간 기록(legs/*.json)이 생길 때마다 한 줄을 찍는다(사용자 12-13 14:00 지시 2). 판정하지 않는다.
  python3 watch_line.py --legs <칸>/legs --scene <tb_drop.yaml> [--follow --until <파일>] [--out lines.txt]
- 계산은 어제 판정 도구 그대로다: 몸 최소 거리 · 구간 시간 · 성공은 metrics.leg_metrics, 가던 중 제자리 회전은
  tb_judge.in_drive_turns, 0.5 s 넘는 멈춤은 tb_judge.long_stops와 같은 규칙(시각을 알려고 같은 고리를 한 번 더
  돌고, 수가 long_stops와 다르면 오류), 실시간 비는 a4_analyze.rtf. 제어 주기는 그 controller 계산 시각 간격의 중앙값.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "results" / "2026-12-12" / "turn_band" / "scripts"))
import tb_judge  # noqa: E402

a4, mt, mv, sm = tb_judge.a4, tb_judge.mt, tb_judge.mv, tb_judge.sm


def stop_times(rec, turn_wz, arrive_m):
    """tb_judge.long_stops와 같은 규칙으로 0.5 s 넘는 멈춤의 (구간 시작부터 초, 길이 초)."""
    t0, t1 = rec["t_start"], rec["t_end"]
    cmd = tb_judge.within(rec["cmd"], t0, t1)
    truth = tb_judge.within(rec["truth"], t0, t1)
    goal = rec["goal"]
    first = next((c[0] for c in cmd if abs(c[1]) > tb_judge.MOVE_V or abs(c[2]) > tb_judge.MOVE_V), None)
    if first is None:
        return []
    cmd = [c for c in cmd if c[0] >= first]

    def stop(c):
        return abs(c[1]) < tb_judge.STOP_V and abs(c[2]) < turn_wz

    out, i = [], 0
    while i < len(cmd):
        if not stop(cmd[i]):
            i += 1
            continue
        j = i
        while j + 1 < len(cmd) and stop(cmd[j + 1]):
            j += 1
        end = cmd[j + 1][0] if j + 1 < len(cmd) else t1
        if end - cmd[i][0] > tb_judge.STOP_S:
            p = sm.pose_at(truth, cmd[i][0]) if truth else None
            if p is None or math.hypot(goal["x"] - p[0], goal["y"] - p[1]) > arrive_m:
                out.append((cmd[i][0] - t0, end - cmd[i][0]))
        i = j + 1
    return out


def control_hz(rec):
    t0, t1 = rec["t_start"], rec["t_end"]
    ts = sorted(c[0] for c in rec.get("compute", []) if c[1] == rec["controller"] and t0 <= c[0] <= t1)
    d = [b - a for a, b in zip(ts, ts[1:]) if b > a]
    return 1.0 / statistics.median(d) if d else None


def _f(v, fmt):
    return "?" if v is None else format(v, fmt)


def format_line(rec, m, turns, stops, rtf, hz):
    who = "TB" if rec["controller"].endswith("_tb") else "A3g"
    st = f"0.5 s 멈춤 {len(stops)}" + (" (" + ", ".join(f"{s:.1f} s {d:.2f} s" for s, d in stops) + ")" if stops else "")
    ok = "성공" if m.get("ok") else f"실패({rec.get('status')})"
    return (f"{who} 판 {rec.get('repeat')}: 제자리 회전 {_f(turns, 'd')} · {st} · 몸 최소 {_f(m.get('body_min_m'), '.3f')} m"
            f" · 닿음 {_f(m.get('collisions'), 'd')} · 구간 {_f(m.get('time_s'), '.1f')} s · 실시간 비 {_f(rtf, '.2f')}"
            f" · 제어 {_f(hz, '.1f')} Hz · {ok}")


def leg_line(rec, scene: Path):
    cfg = {**mv.load(scene), "cmd_period_s": 0.05}
    m = mt.leg_metrics(rec, cfg, mt.footprint(), mt.arena_rects())
    turns = tb_judge.in_drive_turns(rec)
    stops = stop_times(rec, cfg["turn_wz"], cfg["arrive_m"])
    n = tb_judge.long_stops(rec, cfg["turn_wz"], cfg["arrive_m"])
    if len(stops) != n:
        raise RuntimeError(f"stop count {len(stops)} differs from tb_judge.long_stops {n}")
    return format_line(rec, m, turns, stops, a4.rtf(rec), control_hz(rec))


def _alive(pid: int) -> bool:
    import os
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--legs", type=Path, required=True)
    ap.add_argument("--scene", type=Path, required=True)
    ap.add_argument("--follow", action="store_true")
    ap.add_argument("--until", type=Path, help="--follow에서 이 파일이 생기고 새 기록이 없으면 끝")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--parent", type=int, help="--follow에서 이 프로세스가 없어지면 남은 기록을 한 번 더 보고 끝")
    a = ap.parse_args(argv)
    seen: set[Path] = set()
    tries: dict[Path, int] = {}
    while True:
        orphan = a.parent is not None and not _alive(a.parent)
        pending = False  # 아직 찍지 못한 기록(막 쓰였거나 읽기에 실패해 다시 볼 것)
        for f in sorted(a.legs.glob("*.json"), key=lambda x: x.stat().st_mtime) if a.legs.is_dir() else []:
            if f in seen:
                continue
            if a.follow and not orphan and time.time() - f.stat().st_mtime < 1.0:
                pending = True  # 아직 쓰는 중일 수 있다
                continue
            try:
                if f.stat().st_size == 0:
                    raise ValueError("empty")
                rec = json.loads(f.read_text(encoding="utf-8"))
            except ValueError:
                tries[f] = tries.get(f, 0) + 1
                if a.follow and not orphan and tries[f] < 5:
                    pending = True  # 다 쓰기 전에 읽었을 수 있다: 다음 순회에 다시
                    continue
                rec = None
            seen.add(f)
            try:
                line = leg_line(rec, a.scene) if rec is not None else f"{f.name}: 읽기 실패(빈 파일이거나 JSON 아님)"
            except Exception as e:  # 보기용: 한 기록이 틀려도 다음 줄은 찍는다
                line = f"{f.name}: 계산 실패 {type(e).__name__}: {e}"
            print(line, flush=True)
            if a.out:
                with a.out.open("a", encoding="utf-8") as o:
                    o.write(line + "\n")
        if not a.follow or orphan or (a.until and a.until.exists() and not pending):
            return 0
        time.sleep(2.0)


if __name__ == "__main__":
    sys.exit(main())
