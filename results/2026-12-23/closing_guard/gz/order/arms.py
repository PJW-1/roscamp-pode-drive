#!/usr/bin/env python3
"""단계 4(README 2.4) 칸 견주기: arms.py <결과 폴더>   그 아래 */verdict.json(judge.py)을 칸(off · stop · dodge)으로 묶어
기준 (a) ~ (f)와 기록만 항목, 조기 종료 표시를 찍는다. 다시 돈 판(무효)은 따로 적고 기준 셈에서 뺀다(접촉 · 격리는 따로 보인다).
arms.py <결과 폴더> --early <칸>   그 칸의 앞 2 유효판이 같은 까닭으로 실패했으면 그 까닭을 찍고 0, 아니면 1로 끝난다(batch.sh)"""
import json
import statistics as st
import sys
from pathlib import Path

ARMS = ("off", "stop", "dodge")


def runs(root):
    out = []
    for f in sorted(Path(root).glob("*/verdict.json"), key=lambda p: p.stat().st_mtime):
        v = json.loads(f.read_text(encoding="utf-8"))
        v["name"] = f.parent.name
        out.append(v)
    return out


# 판 하나로 정해지는 README 2.4 실패 까닭((a) 닿음 · (b) 격리 · 위반 · (c) 출고 · (e) 서로 막힘 · (f) 정체 잘못).
# 모니터 FAIL · 청소 2바퀴는 바탕 판의 기준이라 조기 종료에 쓰지 않는다
README_FAILS = ("접촉", "격리", "위반", "출고", "서로 막힘", "정체 잘못")


def early(rows, arm):
    """칸의 앞 2 유효판이 함께 가진 실패 까닭(없으면 빈 목록)."""
    first = [r for r in rows if r.get("arm") == arm and r.get("valid")][:2]
    if len(first) < 2:
        return []
    def reasons(r):  # 접촉은 짝(벽 · 상자 · 어느 로봇)까지 같아야 같은 까닭
        fails = set(r.get("fails") or []) & set(README_FAILS)
        return (fails - {"접촉"}) | {f"접촉 {c}" for c in (r.get("contacts") or []) if "접촉" in fails}
    return sorted(reasons(first[0]) & reasons(first[1]))


def table(rows):
    by = {a: [r for r in rows if r.get("arm") == a and r.get("valid")] for a in ARMS}
    bad = [r for r in rows if not r.get("valid")]
    s = {a: {"runs": len(by[a]),
             "contacts": sum(sum((r.get("contact_events") or {c: 1 for c in r.get("contacts") or []}).values())
                             for r in by[a]),
             "isolated": sum(r.get("isolated") or 0 for r in by[a]),
             "violations": sum(len(r.get("violations") or []) for r in by[a]),
             "all_shipped": [bool(r.get("all_shipped")) for r in by[a]],
             "order_s": st.mean([r["order_s"] for r in by[a] if r.get("order_s") is not None])
             if any(r.get("order_s") is not None for r in by[a]) else None,
             "mutual_block": sum(len(r.get("mutual_block") or []) for r in by[a]),
             "face_meets": sum(r.get("face_meets") or 0 for r in by[a]),
             "stall_misjudged": sum(r.get("stall_misjudged") or 0 for r in by[a]),
             "stall_after_cap": sum(r.get("stall_after_cap") or 0 for r in by[a]),
             "person_contacts": sum(sum((r.get("person_contacts") or {}).values()) for r in by[a]),
             "stops": sum(g.get("stop", 0) for r in by[a] for g in (r.get("guard") or {}).values()),
             "dodges": sum(g.get("dodge", 0) for r in by[a] for g in (r.get("guard") or {}).values()),
             "early_stop": early(rows, a)} for a in ARMS}
    off = s["off"]
    v = {}
    for a in ("stop", "dodge"):
        x = s[a]
        v[a] = {"a": x["contacts"] <= off["contacts"],
                "b": x["isolated"] <= off["isolated"] and x["violations"] <= off["violations"],
                "c": bool(x["all_shipped"]) and all(x["all_shipped"]),
                "d": None if x["order_s"] is None or off["order_s"] is None else x["order_s"] <= 1.20 * off["order_s"],
                "e": False if x["mutual_block"] else "확인 못 함" if x["face_meets"] == 0 else True,
                "f": x["stall_misjudged"] == 0}
    v["off"] = {"c": bool(off["all_shipped"]) and all(off["all_shipped"])}
    return s, v, bad


def main(argv):
    rows = runs(argv[0])
    if len(argv) > 2 and argv[1] == "--early":
        why = early(rows, argv[2])
        print(",".join(why))
        return 0 if why else 1
    s, v, bad = table(rows)
    for a in ARMS:
        print(f"== {a}: {json.dumps(s[a], ensure_ascii=False)}")
    for a in ("stop", "dodge"):
        x, o = s[a], s["off"]
        print(f"== {a} 기준: (a) 닿음 {x['contacts']} ≤ 끔 {o['contacts']} {v[a]['a']} | (b) 격리 {x['isolated']} ≤ 끔 {o['isolated']}"
              f" · 위반 {x['violations']} ≤ 끔 {o['violations']} {v[a]['b']} | (c) 판마다 모두 출고 {x['all_shipped']} {v[a]['c']} |"
              f" (d) 주문 시간 {x['order_s']} ≤ 1.20 × 끔 {o['order_s']} {v[a]['d']} | (e) 서로 막힘 {x['mutual_block']}"
              f" (마주 본 만남 {x['face_meets']}) {v[a]['e']} | (f) 정체 잘못 {x['stall_misjudged']}"
              f" (상한 뒤 {x['stall_after_cap']}) {v[a]['f']}")
    print(f"== off (c) 판마다 모두 출고 {s['off']['all_shipped']} {v['off']['c']}")
    if bad:
        print("== 무효 판(셈에서 뺌): " + "; ".join(f"{r['name']} {r.get('arm')} why={r.get('why')} 닿음={r.get('contacts')}"
                                           f" 격리={r.get('isolated')}" for r in bad))
    if any(len(s[a]["all_shipped"]) < 3 for a in ARMS):
        print("== 칸마다 3 유효판이 아니다: 판정 못 함 또는 조기 종료")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
