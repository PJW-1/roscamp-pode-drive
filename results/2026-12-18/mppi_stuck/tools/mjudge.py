#!/usr/bin/env python3
"""mjudge.py: plan.md 4절 기준으로 묶음(p · r)마다 켬 3판을 끔 3판(12-18 box3_1 ~ 3)과 견준다.
읽는 것: 판 폴더의 verdict.json(gz/judge.py) · stay.json(tools/stay.py) · events.csv · launch.log · live_params.txt,
끔의 머묾은 이 폴더의 stay_off.json(같은 stay.py로 잰 것). 쓰는 것: table.md · judge.json(이 폴더)."""
import csv
import json
import re
import statistics as st
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent.parent
OFF_ROOT = Path.home() / "gz_runs/real1217_1218"
ROOT = Path.home() / "gz_runs/mppi1218"
CARRIERS = ("pode1", "pode2")
ASKED = {o["id"]: o["at_s"] for o in yaml.safe_load((HERE / "gz/gz_v7_6.yaml").read_text())["orders"]}
A3G = "FollowPathMPPI_G_settle_A3_e_f_g"
SIMPLE = ("nav2_controller::SimpleProgressChecker", "10.0", None, "False")
WANT = {"p": {"carrier": ("nav2_controller::PoseProgressChecker", "3.0", "0.5", "False"), "cleaner": SIMPLE},
        "r": {"carrier": ("nav2_controller::SimpleProgressChecker", "10.0", None, "True"), "cleaner": SIMPLE}}
KEYS = ("progress_checker.plugin", "progress_checker.movement_time_allowance",
        "progress_checker.required_movement_angle", f"{A3G}.regenerate_noises")


def live_ok(folder, s):
    """다시 물은 live_params2.txt(gz/live_watch.sh), 없으면 run.sh의 live_params.txt가 묶음 값과 같으면 빈 글, 아니면 까닭."""
    f = next((folder / n for n in ("live_params2.txt", "live_params.txt") if (folder / n).exists()), None)
    if f is None:
        return "no live_params"
    got = {}
    for line in f.read_text().splitlines():
        robot, key, rest = (line.split(" ", 2) + ["", ""])[:3]
        m = re.search(r"value is: (\S+)", rest)
        got[(robot, key)] = m[1] if m else None
    bad = []
    for robot in ("pode1", "pode2", "pode3"):
        want = WANT[s]["cleaner" if robot == "pode3" else "carrier"]
        for key, w in zip(KEYS, want, strict=True):
            if got.get((robot, key)) != w:
                bad.append(f"{robot} {key}={got.get((robot, key))} want {w}")
    return "; ".join(bad)


def order_times(folder):
    with open(folder / "events.csv", encoding="utf-8") as f:
        shipped = {e["detail"].split()[0]: float(e["time_s"]) for e in csv.DictReader(f) if e["code"] == "ORDER_SHIPPED"}
    return [shipped[i] - ASKED[i] for i in ASKED if i in shipped]


def records(folder):
    with open(folder / "events.csv", encoding="utf-8") as f:
        ev = list(csv.DictReader(f))
    log = (folder / "launch.log").read_text(errors="replace")
    timing = {m[1]: dict(p50=float(m[2]), p95=float(m[3]), max=float(m[4])) for m in re.finditer(
        rf"\[(pode\d)\.controller_server\]: timing_total {A3G}: n=\d+ p50=([\d.]+) p95=([\d.]+) max=([\d.]+)", log)}
    return dict(local_yield={r: sum(e["source"] == r and e["code"] == "LOCAL_YIELD" for e in ev) for r in ("pode1", "pode2", "pode3")},
                timing={r: timing.get(r) for r in CARRIERS})


def run_row(folder, stay, s=None):
    v = json.loads((folder / "verdict.json").read_text())
    took = order_times(folder)
    walls = [c for c in v.get("contacts", []) if c.endswith(":walls")]
    # 띠 안 진열대 · 벽 접촉(tools/band.py가 판 폴더에 쓴 band.json에서 맞닿은 점이 모두 띠 안)은 기준 2에서 뺀다(plan.md 4절)
    band = json.loads((folder / "band.json").read_text()) if (folder / "band.json").exists() else {}
    inside = [c for c in walls if band.get(c.split(":")[0], {}).get("verdict") == "all inside the band"]
    unchecked = [c for c in walls if c.split(":")[0] not in band]
    why = list(v.get("why", [])) + ([w] if s and (w := live_ok(folder, s)) else [])
    return dict(name=folder.name, valid=v.get("valid") and not why[len(v.get("why", [])):], why=why,
                contacts=v.get("contacts", []), walls_contacts=walls, band_inside=inside, walls_unchecked=unchecked, isolated=v.get("isolated"),
                violations=len(v.get("violations") or []), all_shipped=v.get("all_shipped"),
                monitor_pass="모니터" not in v.get("fails", []), took=took, laps=v.get("laps"),
                duration_s=v.get("duration_s"), n_stay=stay["n_stay"], stay_s=stay["stay_s"],
                stays=stay["stays"], n_pass=stay["n_pass"], pass_over3=stay["pass_over3"],
                pass_over3_s=stay["pass_over3_s"], progress_fails=stay["fails"], **records(folder))


def pick(s):
    """자리마다 처음 유효한 판. 무효 판은 따로 돌려준다."""
    used, dropped = [], []
    for k in (1, 2, 3):
        for again in ("", "b", "c", "d"):  # d: 사용자 결정으로 더 돈 판(p_2d)
            folder = ROOT / f"{s}_{k}{again}"
            if not (folder / "verdict.json").exists():
                continue
            row = run_row(folder, json.loads((folder / "stay.json").read_text())[folder.name], s)
            (used if row["valid"] else dropped).append(row)
            if row["valid"]:
                break
    return used, dropped


def total(rows):
    took = [t for r in rows for t in r["took"]]
    band = [c for r in rows for c in r["walls_contacts"]]
    return dict(runs=len(rows), n_stay=sum(r["n_stay"] for r in rows), stay_s=round(sum(r["stay_s"] for r in rows), 1),
                contacts=sum(len(r["contacts"]) - len(r["band_inside"]) for r in rows), walls_contacts=len(band),
                band_inside=sum(len(r["band_inside"]) for r in rows), walls_unchecked=sum(len(r["walls_unchecked"]) for r in rows),
                isolated=sum(r["isolated"] or 0 for r in rows), violations=sum(r["violations"] for r in rows),
                all_shipped=all(r["all_shipped"] for r in rows), monitor_pass=all(r["monitor_pass"] for r in rows),
                orders=len(took), order_mean=round(st.mean(took), 2) if took else None,
                n_pass=sum(r["n_pass"] for r in rows), pass_over3=sum(r["pass_over3"] for r in rows),
                pass_over3_s=round(sum(r["pass_over3_s"] for r in rows), 1))


def main():
    off_stay = json.loads((HERE / "stay_off.json").read_text())
    off = [run_row(OFF_ROOT / n, off_stay[n]) for n in ("box3_1", "box3_2", "box3_3")]
    T = {"off": total(off)}
    out = {"off": {"total": T["off"], "runs": off}}
    for s in sys.argv[1:] or ["p", "r"]:
        used, dropped = pick(s)
        if not used:
            continue
        t = total(used)
        o = T["off"]
        bars = {
            "1 머묾": t["n_stay"] < o["n_stay"] and t["stay_s"] < o["stay_s"],
            # contacts는 띠 안 진열대 · 벽 접촉을 뺀 수. 어느 쪽이든 band.json으로 띠를 확인하지 않은 진열대 · 벽 접촉이 있으면
            # 판정하지 않는다(None): 끔 쪽이 부풀면 켬이 잘못 합격하고, 켬 쪽은 빼야 할 것을 센다(12-18 Codex 재검토)
            "2 접촉": None if t["walls_unchecked"] or o["walls_unchecked"] else t["contacts"] <= o["contacts"],
            "3 격리 · 위반": t["isolated"] == 0 and t["violations"] == 0,
            "4 주문 시간": (t["all_shipped"] and t["monitor_pass"] and t["order_mean"] is not None
                         and t["order_mean"] <= round(o["order_mean"] * 1.2, 2)),
        }
        out[s] = {"total": t, "bars": bars, "pass": len(used) == 3 and all(v is True for v in bars.values()),
                  "runs": used, "dropped": dropped,
                  "walls_to_check": [f"{r['name']}:{c}" for r in off + used + dropped for c in r["walls_unchecked"]]}
        T[s] = t
    (HERE / "judge.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
    lines = ["| | " + " | ".join(T) + " |", "|---" * (len(T) + 1) + "|"]
    for key, label in (("runs", "유효한 판"), ("n_stay", "머묾 3 s 넘음(번)"), ("stay_s", "머묾 합(s)"), ("contacts", "접촉(띠 안 뺌)"),
                       ("band_inside", "뺀 띠 안 진열대 · 벽 접촉"), ("walls_contacts", "진열대 · 벽 접촉(띠 안 포함)"), ("isolated", "격리"), ("violations", "위반"),
                       ("orders", "출고"), ("order_mean", "주문 평균(s)"), ("n_pass", "그 점을 지남(번)"),
                       ("pass_over3", "8 cm 안 3 s 넘음(번)"), ("pass_over3_s", "그 합(s)")):
        lines.append(f"| {label} | " + " | ".join(str(T[c][key]) for c in T) + " |")
    print("\n".join(lines))
    for s in T:
        if s == "off":
            continue
        said = ("합격" if out[s]["pass"] else f"판정 전(유효 판 {len(out[s]['runs'])}/3)" if len(out[s]["runs"]) < 3
                else "판정 보류(띠 확인 필요)" if None in out[s]["bars"].values() and False not in out[s]["bars"].values() else "불합격")
        print(f"\n{s}: {said} {out[s]['bars']}"
              + (f" 띠 확인 필요 {out[s]['walls_to_check']}" if out[s]["walls_to_check"] else ""))
        for r in out[s]["runs"] + out[s]["dropped"]:
            print(f"  {r['name']} valid={r['valid']} why={r['why']} stays={[(x['robot'], x['t0'], x['s']) for x in r['stays']]}"
                  f" contacts={r['contacts']} fails={r['progress_fails']} yield={r['local_yield']} timing={r['timing']}")
    (HERE / "table.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
