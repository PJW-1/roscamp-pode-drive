#!/usr/bin/env python3
"""끔 · 켬 세 판씩을 견준 한국어 표. compare.py <판들이 든 폴더>  번호마다 유효한 판 하나(<칸>_<번호>, 무효면 뒤에 b, c가 붙은 판)를 쓴다."""
import json
import math
import statistics as st
import sys
from pathlib import Path

ROWS = (  # (verdict 키, 이름, 단위)
    ("shipped", "출고한 주문", "건"), ("robot_contacts", "로봇끼리 닿음", "번"), ("thing_contacts", "상자 · 진열대 · 벽에 닿음", "번"),
    ("orders_per_min", "분당 주문", "건/분"), ("order_mean_s", "주문 한 건을 끝내는 시간", "s"),
    ("wait_s", "도크로 가다 선 시간", "s"), ("wait_work_s", "그중 WORK 쪽", "s"), ("wait_outbound_s", "그중 OUTBOUND 쪽", "s"),
    ("wait_near_node_s", "그중 대기 지점 15 cm 안", "s"), ("still_s", "제자리 돌기를 뺀 선 시간", "s"), ("stops", "도크로 가다 완전히 선 횟수", "번"),
    ("express_share", "W → O를 급행으로 간 몫", ""), ("back_middle", "되돌아갈 때 가운데 통로", "번"), ("back_south", "되돌아갈 때 아래 통로", "번"),
    ("back_gap", "되돌아갈 때 진열대 틈을 건넘", "번"), ("aisle_changes", "관제가 통로를 바꾼 횟수(기록만)", "번"),
    ("cap_count", "속도 상한이 걸린 횟수", "번"), ("cap_s", "속도 상한이 걸린 시간", "s"), ("first_lap_s", "청소 첫 바퀴(기록만)", "s"))


AGAIN = ("", "b", "c")  # 무효 판을 다시 돈 이름 끝


def dock_stops(root):
    """칸마다 운반 로봇의 도킹 실패로 끝낸 판 수(끔, 켬)."""
    return [sum(dock_stopped(Path(root) / f"{cell}_{k}{again}") for k in (1, 2, 3) for again in AGAIN) for cell in ("off", "on")]


def dock_stopped(folder):
    """판정기가 죽어 verdict.json이 없어도 meta.txt의 끝 줄로 안다."""
    verdict, meta = folder / "verdict.json", folder / "meta.txt"
    return (verdict.exists() and json.loads(verdict.read_text(encoding="utf-8")).get("dock_stop", False)) or (
        meta.exists() and "\nend: DOCKSTOP " in meta.read_text(encoding="utf-8"))


def pick(root):
    """{칸: {번호: verdict}}와 못 쓴 판의 까닭."""
    runs, bad = {"off": {}, "on": {}}, []
    for cell, mine in runs.items():
        for k in (1, 2, 3):
            for name in (f"{cell}_{k}{again}" for again in AGAIN):
                f = root / name / "verdict.json"
                if not f.exists():
                    continue
                v = json.loads(f.read_text(encoding="utf-8"))
                if v["valid"]:
                    mine[k] = v
                    break
                bad.append(f"{name}: {'; '.join(v['why'])}")
    return runs, bad


def stats(off, on):
    """(끔 평균, 켬 평균, 차이, 차이의 표준오차). 판이 두 판보다 적은 칸이 있으면 표준오차는 None."""
    diff = st.mean(on) - st.mean(off)
    se = math.sqrt(st.variance(off) / len(off) + st.variance(on) / len(on)) if min(len(off), len(on)) > 1 else None
    return st.mean(off), st.mean(on), diff, se


def values(runs, key):
    return [v[key] for v in runs.values() if v[key] is not None]


def verdict(runs):
    """사용자 기준 [(이름, 결과, 까닭)]. 결과는 True · False · None(말할 수 없음)."""
    off, on = runs["off"], runs["on"]
    out = [("주문을 모두 출고(끔 · 켬 모든 판)", all(v["all_shipped"] for r in (off, on) for v in r.values()),
            f"끔 {[v['shipped'] for v in off.values()]}, 켬 {[v['shipped'] for v in on.values()]}")]
    a, b, _, _ = stats(values(off, "robot_contacts"), values(on, "robot_contacts"))
    out.append(("로봇끼리 닿음이 끔보다 많지 않음", b <= a, f"한 판 평균 끔 {a:.2f}번, 켬 {b:.2f}번"))
    a, b, d, se = stats(values(off, "orders_per_min"), values(on, "orders_per_min"))
    out.append(("분당 주문이 줄지 않음(차이가 표준오차의 2배 안이면 같음)", None if se is None else d >= -2 * se,
                f"차이 {d:+.3f}" + ("" if se is None else f", 표준오차 {se:.3f}: " + ("같음" if abs(d) <= 2 * se else "늘었음" if d > 0 else "줄었음"))))
    better = []
    for key, name in (("wait_s", "도크로 가다 선 시간"), ("order_mean_s", "주문 한 건을 끝내는 시간")):
        x, y = values(off, key), values(on, key)
        if not x or not y:
            better.append((None, f"{name} 값 없음"))
            continue
        a, b, d, se = stats(x, y)
        clear = "" if se is None else ", 표준오차의 2배를 넘음" if abs(d) > 2 * se else ", 표준오차의 2배 안이라 우연일 수 있음"
        better.append((False if d >= 0 else True if se is not None and d < -2 * se else None, f"{name} {a:.1f} → {b:.1f} s({d:+.1f}{clear})"))
    marks = [ok for ok, _ in better]
    out.append(("나아짐: 선 시간이나 주문 시간이 표준오차의 2배 넘게 줄어듦", True if True in marks else None if None in marks else False,
                "; ".join(t for _, t in better)))
    x, y = values(off, "express_share"), values(on, "express_share")
    if x and y:
        a, b, d, _ = stats(x, y)
        out.append(("급행 스위치: 급행으로 간 몫이 늘어남", d > 0,
                    f"{a:.0%} → {b:.0%}" + (" (끌 때 이미 모두 급행이라 늘 수 없음)" if a >= 1.0 else "")))
    return out


def report(root):
    runs, bad = pick(root)
    out = ["# 세 스위치 끔 · 켬 비교", "", f"유효 판: 끔 {len(runs['off'])}판, 켬 {len(runs['on'])}판. 차이는 켬에서 끔을 뺀 값, 표준오차는 두 평균의 차이의 것이다.", ""]
    out += [f"- 못 쓴 판 {b}" for b in bad] + [""] * bool(bad)
    if not runs["off"] or not runs["on"]:
        return "\n".join([*out, "유효한 판이 없는 칸이 있어 견줄 수 없다."])
    out += ["| 재는 것 | 끔(판마다) | 켬(판마다) | 끔 평균 | 켬 평균 | 차이 | 차이의 표준오차 |", "|---|---|---|---|---|---|---|"]
    for key, name, unit in ROWS:
        off, on = values(runs["off"], key), values(runs["on"], key)
        each = [" · ".join("-" if v[key] is None else f"{v[key]:g}" for v in r.values()) for r in runs.values()]
        nums = ["-"] * 4
        if off and on:
            a, b, d, se = stats(off, on)
            nums = [f"{a:.2f}", f"{b:.2f}", f"{d:+.2f}", "-" if se is None else f"{se:.2f}"]
        out.append(f"| {name}{f' ({unit})' if unit else ''} | {' | '.join([*each, *nums])} |")
    for cell, word in (("off", "끔"), ("on", "켬")):
        mine = runs[cell].values()
        agree = [v["aisle_agree"].split("/") for v in mine]
        alone = sum(len(v["isolated"]) for v in mine)
        out += ["" if cell == "off" else None,
                f"- {word}: 격리된 로봇 {alone}대, 고른 통로와 실제로 탄 통로가 같음 {sum(int(a) for a, _ in agree)}/{sum(int(b) for _, b in agree)}"]
    caps = [c for v in runs["on"].values() for c in v["caps"] if "cap" in c]
    if caps:
        out.append(f"- 켬에서 상한이 걸린 동안 평균 상한 {st.mean(c['cap'] for c in caps):.3f} m/s, 평균 참 속도 {st.mean(c['speed'] for c in caps):.3f} m/s, "
                   f"상한을 1 cm/s 넘은 시간의 몫 {st.mean(c['over'] for c in caps):.0%}. Nav2에 상한이 간 것 {sum(c['nav_min'] is not None for c in caps)}/{len(caps)}번")
    out += ["", "## 기준", ""]
    said = verdict(runs)
    a, b = dock_stops(root)
    said.insert(3, ("도킹 실패로 뺀 판이 끔보다 많지 않음", b <= a, f"끔 {a}판, 켬 {b}판"))
    word = {True: "됨", False: "안 됨", None: "말할 수 없음"}
    out += [f"- {word[ok]}: {name} — {why}" for name, ok, why in said]
    must, gain = said[:4], said[4]
    whole = len(runs["off"]) == len(runs["on"]) == 3
    if not whole or any(ok is None for _, ok, _ in must):
        out += ["", "**종합: 판이 모자라 판정하지 않는다.**"]
    else:
        out += ["", f"**종합: 지켜야 할 넷은 {'모두 됨' if all(ok for _, ok, _ in must) else '안 된 것이 있음'}, 나아짐은 {word[gain[1]]}.**"]
    return "\n".join(line for line in out if line is not None)


if __name__ == "__main__":
    print(report(Path(sys.argv[1])))
