"""Judges one restart-recovery run against criteria.md. Reads only the files of the run directory.

python3 judge.py <run dir>   -> prints one line per criterion and VERDICT PASS/FAIL, writes verdict.txt
"""
import json
import re
import sys
from pathlib import Path

LOG_T = re.compile(r"\[(\d{10}\.\d+)\]")


def rows(path):
    p = Path(path)
    return [json.loads(line) for line in p.read_text(encoding="utf-8").splitlines() if line.strip()] \
        if p.exists() else []


def text(path):
    p = Path(path)
    return p.read_text(encoding="utf-8", errors="replace") if p.exists() else ""


def first_line(log, pattern):
    for line in log.splitlines():
        m = re.search(pattern, line)
        if m:
            t = LOG_T.search(line)
            return m, (float(t.group(1)) if t else None), line.strip()
    return None, None, ""


def assigned(assign_rows, robot=None, order=None, after=None, before=None):
    out = []
    for r in assign_rows:
        if (after is not None and r["t"] < after) or (before is not None and r["t"] >= before):
            continue
        for a in r["assignments"]:
            if (robot is None or a["robot"] == robot) and (order is None or a["order"] == order) and a["order"]:
                out.append((r["t"], a))
    return out


def status_at(robot_rows, robot, after):
    for r in robot_rows:
        if r["t"] >= after:
            for s in r["robots"]:
                if s["robot"] == robot:
                    return r["t"], s
    return None, None


def main(run):
    run = Path(run)
    launch, fleet_b, stub_b = text(run / "launch.log"), text(run / "fleet_b.log"), text(run / "stub_b.log")
    runlog = text(run / "run.log")
    events, robots, assigns = rows(run / "events.jsonl"), rows(run / "robots.jsonl"), rows(run / "assignments.jsonl")
    reinst = {r["robot"]: r for r in rows(run / "reinstate.jsonl")}
    res = {}

    # C0
    a_wait = "RECOVERY_WAIT" in launch
    a_gone = "fleet A gone: yes" in runlog
    res["C0"] = (a_wait and a_gone and bool(fleet_b),
                 f"fleet A RECOVERY_WAIT in launch.log={a_wait}, fleet A gone={a_gone}, fleet B log={bool(fleet_b)}")

    # C1
    m, t_rec, line = first_line(fleet_b, r"recovered epoch (\d+): (\d+) open trips, basket check \[(.*?)\]")
    # the stub logs "hello <request.node> boot_id=... epoch=N"; fleet_manager sends node "fleet"
    hello = re.findall(r"hello \S+ boot_id=\S+ epoch=(\d+)", stub_b)
    ok1 = bool(m) and m.group(2) == "2" and m.group(1) in hello
    res["C1"] = (ok1, f"fleet B: {line or 'no recovered line'}; stub B hello epochs {hello}")

    # C2
    checked = set(re.findall(r"'([^']+)'", m.group(3))) if m else set()
    st = {}
    for robot in ("pode1", "pode2", "pode3"):
        st[robot] = status_at(robots, robot, t_rec or 0)[1] if t_rec else None
    s_ok = (checked == {"pode1", "pode3"} and all(st[r] and st[r]["fault"] == "NONE" and st[r]["reason"] == "BASKET_CHECK"
                                                 for r in ("pode1", "pode3"))
            and st["pode2"] is not None and st["pode2"]["reason"] != "BASKET_CHECK")
    res["C2"] = (s_ok, f"basket check {sorted(checked)}; first status after recovery: "
                 + ", ".join(f"{r} {st[r]['fault']}/{st[r]['reason'] or '-'}" if st[r] else f"{r} none"
                             for r in st))

    # C3
    o1 = assigned(assigns, order="O-001", after=t_rec or 0)
    o1_reports = [ln for ln in stub_b.splitlines() if "report_trip O-001 " in ln]
    res["C3"] = (t_rec is not None and not o1 and not o1_reports,
                 f"O-001 assignments after recovery: {len(o1)}, stub B report_trip O-001 lines: {len(o1_reports)}")

    # C4
    o2 = assigned(assigns, robot="pode2", order="O-002", after=t_rec or 0)
    o2_in_time = [x for x in o2 if t_rec and x[0] - t_rec <= 90]
    o2_shipped = [ln.strip() for ln in stub_b.splitlines() if re.search(r"report_trip O-002 SHIPPED", ln)]
    other_o2 = {a["robot"] for _, a in assigned(assigns, order="O-002", after=t_rec or 0)}
    res["C4"] = (bool(o2_in_time) and bool(o2_shipped),
                 f"O-002 to pode2 at +{(o2[0][0] - t_rec):.1f} s after recovery" if o2 and t_rec else
                 f"O-002 holders after recovery: {sorted(other_o2)}")
    res["C4"] = (res["C4"][0], res["C4"][1] + f"; SHIPPED lines: {len(o2_shipped)}")

    # C5 / C6
    r1 = reinst.get("pode1", {})
    t_r1 = r1.get("t_answer")
    p1_before = assigned(assigns, robot="pode1", after=t_rec or 0, before=t_r1) if t_r1 else None
    res["C5"] = (t_r1 is not None and not p1_before,
                 f"pode1 assignments between recovery and reinstate: {p1_before if p1_before is not None else 'no reinstate'}")
    st1_t, st1 = status_at(robots, "pode1", t_r1) if t_r1 else (None, None)
    ev = [e for e in events if e["code"] == "ROBOT_REINSTATED" and "pode1" in (e["source"] + e["detail"])]
    ev_any = [e for e in events if e["code"] == "ROBOT_REINSTATED"]
    res["C6"] = (r1.get("accepted") is True and st1 is not None and st1["reason"] != "BASKET_CHECK" and bool(ev or ev_any),
                 f"reinstate pode1 -> accepted={r1.get('accepted')} reason={r1.get('reason')!r}; "
                 f"status after: {st1['fault'] + '/' + (st1['reason'] or '-') if st1 else 'none'}; "
                 f"ROBOT_REINSTATED events: {[(e['source'], e['detail'][:60]) for e in ev_any]}")

    # C7
    p1_after = [(t, a) for t, a in assigned(assigns, robot="pode1", after=t_r1 or 1e18)
                if a["order"] in ("O-003", "O-004")]
    p1_orders = sorted({a["order"] for _, a in p1_after})
    shipped = [o for o in p1_orders if re.search(rf"report_trip {o} SHIPPED", stub_b)]
    res["C7"] = (bool(p1_after) and bool(shipped),
                 f"pode1 orders after reinstate: {p1_orders}, SHIPPED in stub B: {shipped}")

    # C8
    r3 = reinst.get("pode3", {})
    p3 = assigned(assigns, robot="pode3", after=t_rec or 0)
    res["C8"] = (r3.get("accepted") is False and "revived hold" in (r3.get("reason", "") + r3.get("detail", ""))
                 and not p3,
                 f"reinstate pode3 -> accepted={r3.get('accepted')} reason={r3.get('reason')!r} "
                 f"detail={r3.get('detail', '')!r}; pode3 assignments after recovery: {len(p3)}")

    # C9
    res["C9"] = ("C9: fleet B alive at the end" in runlog, "run.log C9 line")

    lines = [f"{k} {'PASS' if v[0] else 'FAIL'}: {v[1]}" for k, v in res.items()]
    verdict = "PASS" if all(v[0] for v in res.values()) else "FAIL"
    lines.append(f"VERDICT {verdict}")
    (run / "verdict.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


if __name__ == "__main__":
    main(sys.argv[1])
