"""판 기록(legs/*.json)을 세어 표와 판정을 낸다. 사용: score.py <OUT/legs> [표를 적을 파일]. 기준은 README.md 3절."""
import json
import statistics as st
import sys
from pathlib import Path

RL, FREE, MPPI = "FollowPathRLEscape", "FollowPathRLEscapeNoStop", "FollowPathMPPI_G_settle_A3_e_f_g"
KINDS, MIN_VALID, MIN_OUT, MAX_TOUCH, MIN_RTF = ("shelf", "box", "keepout"), 17, 0.75, 0.20, 0.9


def cell(legs):
    ok = [r for r in legs if not r["void"]]
    out = [r["escape_s"] for r in ok if r["escape_s"] is not None]
    touch = sum(r["touch_s"] is not None for r in ok)
    late = [r for r in ok if r["escape_s"] is None and r["touch_s"] is None]
    return {"n": len(ok), "void": len(legs) - len(ok), "out": len(out), "touch": touch, "late": len(late),
            "ended": sum(r["status"] != "RUNNING" for r in late),
            "rtf": sum(r["dt_s"] for r in ok) / max(sum(r["wall_s"] for r in ok), 1e-9),
            "median_s": round(st.median(out), 2) if out else None,
            "still": sum(max((abs(v) for _, v, _ in r["cmd"]), default=0) < 0.005 for r in late)}


legs = [json.loads(p.read_text(encoding="utf-8")) for p in sorted(Path(sys.argv[1]).glob("*.json"))]
lines = ["| 막힘 | controller | 센 판 | 무효 | 빠져나옴 | 닿음 | 못 나옴(시한 전에 스스로 끝남 · 앞뒤로 안 움직임) | 걸린 시간 가운데값 s | Isaac의 같은 자세 | 실시간 비 |",
         "|---|---|---|---|---|---|---|---|---|---|"]
verdict = {}
for kind in (*KINDS, "all"):
    for name in (RL, FREE, MPPI):
        rs = [r for r in legs if r["controller"] == name and kind in (r["kind"], "all")]
        if not rs:
            continue
        c = cell(rs)
        ref = sum(r["isaac"]["escape_s"] is not None and r["isaac"]["escape_s"] <= 10.0 for r in rs)
        lines.append(f"| {kind} | {name} | {c['n']} | {c['void']} | {c['out']} | {c['touch']} | {c['late']} ({c['ended']} · {c['still']}) | {c['median_s']} | "
                     + (f"{ref}/{len(rs)}" if name != MPPI else "-") + f" | {c['rtf']:.2f} |")
        if name == RL and kind != "all":
            verdict[kind] = ("판정 못 함" if c["n"] < MIN_VALID or c["rtf"] < MIN_RTF else
                             "된다" if c["out"] >= MIN_OUT * c["n"] and c["touch"] <= MAX_TOUCH * c["n"] else "안 된다")
lines += ["", "판정(README.md 3절): " + ", ".join(f"{k} **{v}**" for k, v in verdict.items())]
text = "\n".join(lines) + "\n"
print(text)
if len(sys.argv) > 2:
    Path(sys.argv[2]).write_text(text, encoding="utf-8")
