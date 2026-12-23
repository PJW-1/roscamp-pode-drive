#!/usr/bin/env python3
"""per_bag/*.json에서 README 2.2절 판정 (a)(b)(c)와 표를 만든다. 출력: tables.md (summary.md가 옮겨 씀).

사용법: python3 summarize.py [per_bag 폴더] [출력 md]
"""
import json
import math
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
ORDER = ["1223_c1", "1223_c1b", "1223_c2", "1223_c2b", "1223_c2c", "1223_c3"]
CAUSES = ["turn_in_place", "wall_shelf", "self_return", "scan_gap", "other"]


def main():
    src = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE / "per_bag"
    out = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE / "tables.md"
    rows = []
    for run in ORDER:
        for f in sorted(src.glob(f"{run}_pode*.json")):
            rows.append(json.loads(f.read_text()))
    fwd = sum(r["fwd_s"] for r in rows)
    bad = sum(r["unjustified_stops"] for r in rows)
    bad_s = sum(r["unjustified_stop_s"] for r in rows)
    just = sum(r["justified_stops"] for r in rows)
    dodge_bad = sum(r["unjustified_dodges"] for r in rows)
    dodge = sum(r["dodge_candidates"] for r in rows)
    rate = bad / (fwd / 600.0) if fwd else math.nan
    frac = bad_s / fwd if fwd else math.nan
    L = []
    L.append("## 판정 (README 2.2절 기준, 모든 로봇 합)\n")
    L.append(f"- 전진 주행 시간(cmd_vel 전진 > 0.01 m/s): {fwd:.1f} s = {fwd / 60:.2f} 분")
    L.append(f"- 멈춤 {bad + just}번: 정당함 {just}, 괜히 멈춤 {bad}")
    L.append("")
    L.append("| 기준 | 값 | 바 | 판정 |")
    L.append("|---|---|---|---|")
    L.append(f"| (a) 괜히 멈춤 / 전진 10분 | {bad}번 / {fwd / 600:.3f} = **{rate:.1f}** | ≤ 1 | "
             f"{'합격' if rate <= 1 else '**불합격**'} |")
    L.append(f"| (b) 괜히 멈춘 시간 / 전진 시간 | {bad_s:.2f} s / {fwd:.1f} s = **{100 * frac:.1f} %** | ≤ 1 % | "
             f"{'합격' if frac <= 0.01 else '**불합격**'} |")
    L.append(f"| (c) 괜히 비키기 후보 | **{dodge_bad}**번 (후보 {dodge}번 가운데) | 0 | "
             f"{'합격' if dodge_bad == 0 else '**불합격**'} |")
    L.append("")
    L.append("## bag마다\n")
    L.append("| bag | 전진 s | cmd_vel 수 | odom 움직임 s | 걸림 | 덩이 | 멈춤 | 정당 | 괜히 | 괜히 s | 비키기 후보 (괜히) | "
             "tf 놓침 | 견준 로봇 | 사람 검출 | map fit |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        L.append(f"| {r['run']} {r['robot']} | {r['fwd_s']} | {r['cmd_msgs']} | {r['odom_move_s']} | {r['hits']} | "
                 f"{r['episodes']} | {r['stops']} | {r['justified_stops']} | {r['unjustified_stops']} | "
                 f"{r['unjustified_stop_s']} | {r['dodge_candidates']} ({r['unjustified_dodges']}) | {r['tf_miss']} | "
                 f"{','.join(r['peers_known']) or '-'} | {'있음' if r['persons_known'] else '없음'} | {r['map_fit']} |")
    L.append("")
    # 까닭
    ev_bad = [(r, e) for r in rows for e in r["events"] if e["stop"] and not e["justified"]]
    c = Counter(e["cause"] for _, e in ev_bad)
    rev = Counter(e["cause"] for _, e in ev_bad if e["revealed"] >= 0.5)
    pic = Counter(e["cause"] for _, e in ev_bad if e["peer_in_cone"])
    secs = Counter()
    for _, e in ev_bad:
        secs[e["cause"]] += e["stop_s"]
    L.append("## 괜히 멈춤의 까닭 (기록만)\n")
    L.append("| 까닭 | 수 | 시간 s | 그 가운데 revealed ≥ 0.5 | 그 가운데 다른 로봇이 정면 0.45 m 안(가까워지지 않음) |")
    L.append("|---|---|---|---|---|")
    for k in CAUSES:
        L.append(f"| {k} | {c[k]} | {secs[k]:.2f} | {rev[k]} | {pic[k]} |")
    L.append(f"| 합 | {len(ev_bad)} | {sum(secs.values()):.2f} | {sum(rev.values())} | {sum(pic.values())} |")
    L.append("")
    ys = [e for _, e in ev_bad]
    if ys:
        rv = sorted(e["revealed"] for e in ys)
        L.append(f"- revealed(걸린 레이 가운데 1 s 전 스캔에 가까운 점이 없던 비율) 가운데값 {rv[len(rv) // 2]:.2f}, "
                 f"≥ 0.5인 것 {sum(1 for x in rv if x >= 0.5)}/{len(rv)}")
        ov = Counter(e["old_view"] for e in ys)
        L.append(f"- old_view(걸린 점을 1 s 전 라이다에서 본 방향의 빔): {dict(ov)} — no_return: 돌아오지 않음, "
                 "saw_past: 그 점보다 멀리 봄(그 자리에 없었다), occluded: 더 가까운 것에 가림, seen: 그 자리에 보였음")
        for k in CAUSES:
            sub = Counter(e["old_view"] for e in ys if e["cause"] == k)
            if sub:
                L.append(f"  - {k}: {dict(sub)}")
        st = Counter(e["state"] for e in ys)
        L.append(f"- 그때 FSM 상태: {dict(st)}")
        md = sorted(e["map_dist"] for e in ys if e["map_dist"] is not None)
        L.append(f"- 첫 걸림의 걸린 레이 점 가운데 지도 점유 칸에 가장 가까운 것의 거리(map_dist) 가운데값 {md[len(md) // 2]:.3f} m, 0.05 m 안 {sum(1 for x in md if x <= 0.05)}"
                 f"/{len(md)}")
        sp = sorted(abs(e["v"]) for e in ys)
        L.append(f"- 그때 로봇 |v| 가운데값 {sp[len(sp) // 2]:.3f} m/s, |w| > 0.3 {sum(1 for e in ys if abs(e['w']) > 0.3)}번")
        L.append("")
    # 사건 목록
    L.append("## 괜히 멈춤 사건 목록\n")
    L.append("t0 = bag 첫 메시지부터 s(로봇 bag 수신 시각), 멈춘 시간 = 덩이와 전진 명령 구간의 겹침, 방향 · 거리 = 덩이 첫 걸림의 걸린 레이(나란히 2개 이상인 줄)(base 기준 도, 라이다에서 m), "
             "v · w = odom, 가장 가까운 로봇 = (이름, 내 라이다에서 m, 정면 기준 도)\n")
    L.append("| bag | t0 | 멈춘 시간 s | 로봇 v | w | cmd v | 상태 | 걸린 방향(도) | 거리(m) | 가장 가까운 로봇 | 까닭 | revealed | old_view | 지도 m |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r, e in ev_bad:
        L.append(f"| {r['run']} {r['robot']} | {e['t0']} | {e['stop_s']} | {e['v']} | {e['w']} | {e['cmd_v']} | {e['state']} | "
                 f"{short(e['bearings'])} | {short(e['ranges'])} | {e['peer']} | {e['cause']} | {e['revealed']} | "
                 f"{e['old_view']} | {e['map_dist']} |")
    L.append("")
    L.append("## 정당한 멈춤\n")
    for r in rows:
        for e in r["events"]:
            if e["stop"] and e["justified"]:
                L.append(f"- {r['run']} {r['robot']} t0 {e['t0']} 멈춘 시간 {e['stop_s']} s: {e['justified']}")
    L.append("")
    L.append("## 비키기 후보 (선 채 1.0 s 넘게 걸림)\n")
    L.append("| bag | t0 | 길이 s | 선 채 겹침 s | 정당함 | 멈춤으로도 셈 | 상태 | 걸린 방향 | 거리 | 가장 가까운 로봇 | 까닭 |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        for e in r["events"]:
            if e["dodge"]:
                L.append(f"| {r['run']} {r['robot']} | {e['t0']} | {e['dur']} | {e['stand_overlap']} | "
                         f"{e['dodge_justified'] or '괜히'} | {'예' if e['stop'] else '아니오'} | {e['state']} | "
                         f"{short(e['bearings'])} | {short(e['ranges'])} | {e['peer']} | {e['cause']} |")
    L.append("")
    L.append("## 자기 몸 점 (기록만, 비키기 설계용)\n")
    L.append("도는 동안(|w| > 0.3) 스캔의 20 % 넘게 base 좌표 같은 1 cm 칸에 남는 base 중심 0.20 m 안 점. 방향은 base 기준 "
             "(0 = 정면, 0 ~ 360으로 적음: 180 = 바로 뒤), 1 ~ 99 백분위(괄호는 최소 ~ 최대).\n")
    L.append("| bag | 도는 스캔 | 칸 수 | 방향 도 | 거리 m (base 중심) | 점이 있는 스캔 비율(전체 / 도는 동안) |")
    L.append("|---|---|---|---|---|---|")
    for r in rows:
        s = r["self_returns"]
        if not s["moving_scans"]:
            L.append(f"| {r['run']} {r['robot']} | 0 | - | 판단 못 함(돌지 않음) | - | - |")
            continue
        b, d = s["bearing_deg"], s["dist_m"]
        L.append(f"| {r['run']} {r['robot']} | {s['moving_scans']} | {len(s['cells'])} | "
                 f"{f'{b[0]} ~ {b[1]} ({b[2]} ~ {b[3]})' if b else '없음'} | "
                 f"{f'{d[0]} ~ {d[1]} ({d[2]} ~ {d[3]})' if d else '없음'} | {s['frac_all']} / {s['frac_moving']} |")
    out.write_text("\n".join(L) + "\n", encoding="utf-8", newline="\n")
    print(f"fwd {fwd:.1f} s, unjustified stops {bad} ({rate:.1f} per 10 min), {bad_s:.2f} s ({100 * frac:.1f} %), "
          f"justified {just}, dodge candidates {dodge} (unjustified {dodge_bad})")


def short(xs):
    return "[" + ", ".join(str(x) for x in xs[:8]) + (", …" if len(xs) > 8 else "") + "]"


if __name__ == "__main__":
    main()
