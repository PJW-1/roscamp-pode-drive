#!/usr/bin/env python3
"""replay_check.py가 남긴 <판>.json 넷을 모아 판정 표(summary_table.md)를 만든다.

사용법: python3 summarize.py <replay 폴더>   (run1 box3_1 box3_2 box3_3 순서로 읽는다)
summary.md의 표 부분은 이 출력을 그대로 옮긴 것이다.
"""
import json
import sys
from pathlib import Path

RUNS = ["run1", "box3_1", "box3_2", "box3_3"]


def fmt_pick(p):
    return "없음" if p is None else f"{p['t']:.1f}"


def main(folder: Path):
    data = {r: json.loads((folder / f"{r}.json").read_text(encoding="utf-8")) for r in RUNS if (folder / f"{r}.json").exists()}
    L = ["### (a) box3_1 접촉", "",
         "| 판 | 두 로봇 | 낮은 쪽 | 접촉 시각 | 그때 참 중심 거리 | 서기 시작 | 앞선 시간 s | 그때 기록 중심 거리 | 높은 쪽 고름 | 합격 |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for r, d in data.items():
        c = d.get("contact")
        if not c:
            continue
        lp = c["low_pick"]
        L.append(f"| {r} | {c['a']} : {c['b']} | {c['low']} | {c['t']} | {c['d_truth']:.3f} | {fmt_pick(lp)} | "
                 f"{c['lead_s'] if c['lead_s'] is not None else '-'} | {'-' if lp is None else format(lp['gap'], '.3f')} | "
                 f"{fmt_pick(c['high_pick'])} | {'합격' if c['pass_a'] else '불합격'} (c {'합격' if c['pass_c'] else '불합격'}) |")
    L += ["", "### (b) · (c) 마주 온 경우", "",
          "| 판 | 두 로봇 | 우선순위 | 낮은 쪽 | 0.30 m 아래로 | 가장 가까운 때 | 최소 참 중심 거리 | 서기 시작 | 앞선 시간 s | 그때 기록 중심 거리 | (b) | 높은 쪽 고름 | (c) |",
          "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    nb = nc = tot = 0
    for r, d in data.items():
        for c in d["cases"]:
            tot += 1
            lp = c["low_pick"]
            nb += c["pass_b"]
            nc += c["pass_c"]
            pri = " / ".join(f"{k} {v}" for k, v in c["pri"].items())
            L.append(f"| {r} | {c['a']} : {c['b']} | {pri} | {c['low']} | {c['t_in']} | {c['t_min']} | {c['d_min']:.3f} | "
                     f"{fmt_pick(lp)} | {c['lead_s'] if c['lead_s'] is not None else '-'} | "
                     f"{'-' if lp is None else format(lp['gap'], '.3f')} | {'합격' if c['pass_b'] else '불합격'} | "
                     f"{fmt_pick(c['high_pick'])} | {'합격' if c['pass_c'] else '불합격'} |")
    L += ["", f"(b) 합격 {nb}/{tot}, (c) 합격 {nc}/{tot}", "",
          "### 진단(판정 아님): 창 안에서 낮은 쪽이 그 상대를 안 고른 까닭별 시간",
          "",
          "까닭: no_leg 다리 없음 · not_moving 보고 상태가 MOVING 아님 · no_line 앞길 모름 · not_ahead 상대가 길 따라 0 ~ 0.60 m 밖 · "
          "off_corridor 길 가운데 선에서 0.20 m 밖 · not_closing 1 s 동안 0.02 m 넘게 안 다가옴 · higher 내가 높은 쪽 · pick 고름. "
          "옆 거리는 상대가 길 따라 앞 0 ~ 0.60 m에 있던 때 가장 작은 값.",
          "",
          "| 판 | 낮은 쪽 → 상대 | 기준 시각 | 까닭별 시간 s | 앞에 있을 때 가장 작은 옆 거리 m |",
          "|---|---|---|---|---|"]
    for r, d in data.items():
        for c in d["cases"] + ([d["contact"]] if d.get("contact") else []):
            w = c["why_not"]
            tt = c.get("t_min", c.get("t"))
            times = ", ".join(f"{k} {v}" for k, v in sorted(w["time_s"].items(), key=lambda kv: -kv[1]))
            lat = "-" if w["min_lateral_ahead_m"] is None else f"{w['min_lateral_ahead_m']:.3f}"
            L.append(f"| {r} | {c['low']} → {c['high']} | {tt} | {times} | {lat} |")
    L += ["",
          "### 기록만", "",
          "| 판 | 서기 시작 수 | 그중 마주 온 경우 밖 | 섰을 때 상대 중심 거리(기록 자세) | 앞길 몰라 판단 안 한 시간 s(로봇별, 까닭) | 판단할 수 있던 시간 s |",
          "|---|---|---|---|---|---|"]
    for r, d in data.items():
        st = d["starts"]
        out = [s for s in st if not s["in_case"]]
        gaps = ", ".join(f"{s['t']:.1f} {s['robot']}→{s['peer']} {s['gap']:.2f}" for s in st) or "-"
        unk = "; ".join(f"{k} {v} ({', '.join(f'{w} {x}' for w, x in d['unknown_why_s'][k].items() if x)})"
                        for k, v in d["unknown_s"].items())
        L.append(f"| {r} | {len(st)} | {len(out)} | {gaps} | {unk} | {d['can_start_s']} |")
    L += ["", "### 참 자세 0.30 m 아래로 든 모든 경우(마주 옴 판정 근거)", "",
          "| 판 | 두 로봇 | 0.30 m 아래로 | 가장 가까운 때 | 최소 m | 0.40 m 위로 | 자기 움직임 a · b m | (참고: 상대를 t-3 s 자리에 둔 값) | 마주 옴 |",
          "|---|---|---|---|---|---|---|---|---|"]
    for r, d in data.items():
        for e in d["episodes"]:
            oa, ob = e.get("own_a"), e.get("own_b")
            own = "-" if oa is None else f"{oa:+.3f} · {ob:+.3f}"
            ref = "-" if e.get("own_a_t0") is None else f"{e['own_a_t0']:+.3f} · {e['own_b_t0']:+.3f}"
            L.append(f"| {r} | {e['a']} : {e['b']} | {e['t_in']} | {e['t_min']} | {e['d_min']:.3f} | {e['t_out']} | "
                     f"{own} | {ref} | {'예' if e.get('head_on') else '아니오'} |")
    (folder / "summary_table.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
