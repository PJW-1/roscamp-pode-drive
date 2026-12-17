#!/usr/bin/env python3
"""주문 판 하나를 ../plan.md의 기준으로 센다. 접촉은 사용자 눈으로 본다. bag을 압축하기 전에 돌린다.

    python3 judge.py <기록 폴더> <TAG> --kit <저장소> [--t1 pode2=20:22:52 ...]

--t1: 물체에 닿은 로봇은 그 시각 앞까지만 AMCL 오차를 잰다. 기준선은 12-16 두 판(na6 · fix1)의 기록이다.
"""
import argparse
import datetime
import json
import sys
import tempfile
from collections import Counter
from pathlib import Path

import numpy as np
import watch_items

BASE = Path.home() / "ros2camp/loc_ekf_1217"   # bags/ · truth/ (na6 · fix1)
BASE_BAGS = {r: [f"na6_{r}", f"fix1_{r}"] for r in ("pode1", "pode2")}
ORDERS, LAPS = 4, 2
BAD = ("CLEAN_STUCK", "ROBOT_ISOLATED", "COMM_LOST", "GOAL_FAILED", "ROBOT_FAULT", "CLEAN_DETOUR_FAILED")


def fleet(path):
    n, zero, shipped, laps, bad, t0, t1 = Counter(), Counter(), set(), 0, [], None, None
    for line in open(path):
        r = json.loads(line)
        t0, t1 = t0 or r.get("t"), r.get("t", t1)
        if r.get("in") == "on_robot_state":
            name, x, y = r["args"][:3]
            n[name] += 1
            zero[name] += x == 0 and y == 0
        elif r.get("out") == "ReportOrderCmd" and r["status"] == "SHIPPED":
            shipped.add(r["order_id"])
        elif r.get("out") == "EventOut":
            laps += r["code"] == "CLEAN_LAP_DONE"
            if r["code"] in BAD:
                bad.append((r["t"], r["robot"], r["code"], str(r["detail"])[:90]))
    return n, zero, shipped, laps, bad, t0, t1


def load_note(path):
    """검출 노드의 CPU · GPU 평균과 최대."""
    if not path.exists():
        return ["검출 노드 부담 기록 없음"]
    rows = np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8", ndmin=1)
    out = []
    for r in sorted(set(rows["robot"])):
        q = rows[rows["robot"] == r]
        out.append(f"{r} 검출 노드: CPU {q['cpu_pct_one_core'].mean():.0f} %(최대 {q['cpu_pct_one_core'].max():.0f}, 한 코어 기준), "
                   f"GPU {q['gpu_pct'].mean():.0f} %(최대 {q['gpu_pct'].max():.0f}), 메모리 {q['rss_mb'].max():.0f} MB")
    return out + [f"GPU 전체: {rows['gpu_all_pct'].mean():.0f} %(최대 {rows['gpu_all_pct'].max():.0f})"] if len(rows) else ["검출 노드 부담 기록이 비었다"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data", type=Path)
    ap.add_argument("tag")
    ap.add_argument("--kit", type=Path, required=True)
    ap.add_argument("--robots", nargs="+", default=["pode1", "pode2", "pode3"])
    ap.add_argument("--t1", nargs="+", default=[])
    a = ap.parse_args()
    sys.path.insert(0, str(a.kit / "tools/real_pode/loc_score"))
    import real_check as rc
    import score as sc
    import truth as tr
    tr.RANGE_FIX.setdefault("pode3", (1.0, 0.0))   # 새 pode3의 라이다 거리 보정은 아직 재지 않았다
    hm = lambda t: datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S")  # noqa: E731
    n, zero, shipped, laps, bad, t0, t1 = fleet(a.data / "fleet" / f"fleet_{a.tag}.jsonl")
    day = datetime.datetime.fromtimestamp(t0).date()
    cut = {k: datetime.datetime.combine(day, datetime.time.fromisoformat(v)).timestamp() for k, v in (x.split("=") for x in a.t1)}
    rows = [("접촉 0", "사용자 확인", "-"),
            (f"주문 모두 출고({ORDERS})", f"{len(shipped)}", len(shipped) >= ORDERS),
            (f"청소 바퀴 끝냄({LAPS})", f"{laps}", laps >= LAPS),
            ("(0,0) 자세 보고 0", " · ".join(f"{k} {zero[k]}/{n[k]}" for k in a.robots),
             all(n[k] and not zero[k] for k in a.robots))]  # 보고가 하나도 없는 로봇은 합격이 아니다
    notes = []
    with tempfile.TemporaryDirectory() as tmp:
        loc = Path(tmp)
        for d in ("bags", "truth"):
            (loc / d).mkdir()
            for b in sum(BASE_BAGS.values(), []):
                f = BASE / d / (b + (".npz" if d == "truth" else ""))
                (loc / d / f.name).symlink_to(f.resolve())
        for r in a.robots:
            bag = a.data / "robot" / r / a.tag
            if not any(bag.glob("*.mcap")):
                rows.append((f"{r} 위치", "bag 없음(압축했으면 푼다)", False))
                continue
            name = f"new_{r}"
            (loc / "bags" / name).symlink_to(bag.resolve())
            T = tr.run(tr.load(loc / "bags" / name, r))
            np.savez_compressed(loc / "truth" / f"{name}.npz", truth=T)
            new = rc.read(loc, [name], {name: cut[r]} if r in cut else {})
            rows.append((f"{r} 위치 잃음 0", f"{new[2]}번", new[2] == 0))
            base = rc.read(loc, BASE_BAGS[r], rc.sweep.T1) if r in BASE_BAGS else None
            for k, unit, i in (("코너 뒤 방향", "도", 0), ("자리", "cm", 1)):
                m, se = sc.mean_se(new[i]) if len(new[i]) else (float("nan"), float("nan"))
                got = f"{m:.2f} ± {se:.2f} {unit} ({len(new[i])}개)"
                if base is None:
                    notes.append(f"{r} AMCL {k} 오차 {got}: 견줄 기록이 없어 적기만 한다. 라이다 거리 보정도 재지 않은 값이다")
                    continue
                b, bse = sc.mean_se(base[i])
                diff, d2, ok = rc.verdict(new[i], base[i])
                rows.append((f"{r} AMCL {k} 오차 늘지 않음", f"{b:.2f} ± {bse:.2f} → {got}, 차이 {diff:+.2f}(허용 {2 * d2:.2f})", ok))
            notes.append(f"{r} 정답 맞춤: 맞은 비율 중앙값 {np.median(T[:, 4]):.2f}, 믿는 스캔 {100 * T[:, 6].mean():.0f} %")
    print(f"# {a.tag} ({hm(t0)} ~ {hm(t1)})\n\n| 기준 | 값 | 판정 |\n|---|---|---|")
    for k, v, ok in rows:
        print(f"| {k} | {v} | {ok if isinstance(ok, str) else '합격' if ok else '**미달**'} |")
    print("\n기록만(판정에 쓰지 않는다):\n")
    notes += watch_items.notes(a.data / "fleet" / f"fleet_{a.tag}.jsonl") + load_note(a.data / "fleet" / f"vision_load_{a.tag}.csv")
    for x in notes + [f"{hm(t)} {r} {c} {d}" for t, r, c, d in bad]:
        print("-", x)


if __name__ == "__main__":
    main()
