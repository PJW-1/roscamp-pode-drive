"""이 폴더의 jsonl로 보고서 표(markdown)를 만든다. python3 tables.py > tables.md"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent


def load(name):
    p = HERE / name
    if not p.exists():
        return []
    return [json.loads(ln) for ln in p.read_text(encoding="utf-8").splitlines() if ln.startswith("{")]


def by_run(rows):
    return {r["run"]: r for r in rows}


def pct(v):
    return "—" if v is None else f"{v * 100:.1f} %"


def group_a():
    ref, ana = load("ref_cc.jsonl"), by_run(load("analysis_cc.jsonl"))
    if not ref:
        return
    print("## (A) 충돌 검사를 켠 참고 판\n")
    print("| 판 | 판 끝(모니터) | 출고 | CLEAN_STUCK | 바퀴 끝 | 가장자리 틈 2~4 cm | 바깥 벽 최소 틈 | 헛멈춤: 충돌 기록 / BLOCKED / 명령 0 |")
    print("|---|---|---|---|---|---|---|---|")
    for r in ref:
        a = ana.get(r["run"], {})
        mon = a.get("monitor") or {}
        f = r.get("false_stops", {})
        print(f"| {r['run']} | {'PASS' if mon.get('pass') else ('시간 상한' if mon.get('timed_out') else '—')} "
              f"| {a.get('shipped', '—')} | {a.get('clean_stuck', '—')} | {a.get('laps_done', '—')} "
              f"| {pct(a.get('edge_follow_in_2_4cm'))} | {r.get('wall_gap_min_mm')} mm "
              f"| {f.get('collision_log')} / {f.get('blocked')} / {f.get('zero_cmd')} |")
    print()
    print("### 원기둥 판\n")
    print("| 판 | 놓기 | 위치 요청(응답 참 / 보낸 수) | 실제 자리와 요청 자리 최대 차 | scan 점 수 | 원기둥 앞 멈춤 구간 | 원기둥 최소 틈 | BLOCKED(원기둥 있을 때) | 미룸 사건 |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in ref:
        c = r.get("cylinder", {})
        if not c.get("place"):
            continue
        stops = "; ".join(f"{s['t0']}~{s['t1']} s, 틈 {s['cyl_gap_mm']} mm, {s['leg']}" for s in r["stops_near_cylinder"]) or "없음"
        blk = "; ".join(f"{b['t0']}~{b['t1']} s {b['leg']}" for b in r["blocked"] if b["cylinder"] != "no") or "없음"
        cc = r.get("clean_counts", {})
        defer = ", ".join(f"{k} {cc[k]}" for k in ("CLEAN_LINE_DEFERRED", "CLEAN_LINE_SKIPPED", "CLEAN_EDGE_BACK", "CLEAN_STUCK") if k in cc) or "없음"
        scan = r.get("scan_on_cylinder", {})
        print(f"| {r['run']} | {'성공' if c['place'].get('ok') else '실패'} {c['place'].get('t')} s "
              f"| {c.get('push_data_true')} / {c.get('push_n')} | {c.get('model_vs_asked_max_m')} m "
              f"| {scan.get('points')} | {stops} | {r.get('cyl_gap_min_mm')} mm ({r.get('cyl_gap_min_t')} s) | {blk} | {defer} |")
    print()
    print("### 헛멈춤 자리(원기둥이 없는 동안)\n")
    print("| 판 | 종류 | 때 | 다리 | 자리(x, y, yaw) | 바깥 벽 틈 |")
    print("|---|---|---|---|---|---|")
    n = 0
    for r in ref:
        for kind, key in (("충돌 기록", "collision_log"), ("BLOCKED", "blocked"), ("명령 0", "zero_cmd")):
            for e in r.get(key, []):
                for f in e["false_parts"]:
                    n += 1
                    print(f"| {r['run']} | {kind} | {f['t0']}~{f['t1']} s | {f['leg']} | ({f['x']}, {f['y']}, {f['yaw_deg']}°) | {f['wall_gap_mm']} mm |")
    if not n:
        print("| — | 없음 | | | | |")
    print()


def split_tables(name, title, ana, zero, along):
    """원인 가르기 표 셋(평균, 최소 표본, 판마다). along: 벽을 따라 잰 좌표 이름(x 또는 y)."""
    sp = load(name)
    if not sp:
        return
    print(f"## {title} (mm, 벽 쪽이 +)\n")
    print("틈 = G0 − E − Y, E = A + O + S + R\n")
    for sub, key in (("표본 평균", "mean_mm"), ("틈이 가장 작은 표본", "at_min_mm")):
        print(f"### {sub}\n")
        print("| 판 | 표본 | 틈 | G0 경로가 준 틈 | E 참 자세 대 경로 | A AMCL | O odom | S FollowWall | R 제어 나머지 | Y yaw | (감쇠 전 shift) |")
        print("|---|---|---|---|---|---|---|---|---|---|---|")
        for r in sp:
            if "n" not in r:
                print(f"| {r['run']} | 분석 실패: {r.get('error')} | | | | | | | | | |")
                continue
            if not r["n"]:
                print(f"| {r['run']} | 0 | | | | | | | | | |")
                continue
            v = r[key]
            print(f"| {r['run']} | {r['n']} | {v['gap']} | {v['G0']} | {v['E']} | {v['A']} | {v['O']} | {v['S']} | {v['R']} | {v['Y']} | {v['S_raw']} |")
        print()
    print("### 판마다\n")
    print(f"| 판 | 기준 2 비율(analyze.py, 판 전체) | 최소 틈 | 2 cm 밑 표본 | 미달 꼴 | 표본 {along} 범위 | 최소 틈 때 ({along}, yaw) | AMCL 갱신 나이 | AMCL 갱신 수 | tf와 차(x, y) | 가장자리 다리 명령 0 구간(판 전체) |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for r in sp:
        a = ana.get(r["run"], {})
        z = zero.get(r["run"], {})
        if not r.get("n"):
            why = "표본 0" if "n" in r else f"분석 실패: {r.get('error')}"
            print(f"| {r['run']} | {pct(a.get('edge_follow_in_2_4cm'))} | {why} | — | — | — | — | — | — | — | {len(z.get('zero_cmd', []))} |")
            continue
        tf = r.get("tf_map_odom_vs_built_max") or {}
        m = r["at_min"]
        lo, hi = r[f"{along}_range"]
        print(f"| {r['run']} | {pct(a.get('edge_follow_in_2_4cm'))} | {r['gap_min_mm']} mm | {r['n_lt_20mm']} / {r['n']} "
              f"| {'예' if r['n_lt_20mm'] else '아니오'} | {lo:.3f}~{hi:.3f} | ({m[along]}, {m['yaw_deg']}°) | {r['at_min_amcl_age_s']} s "
              f"| {r['amcl_updates_in_stub']} | {tf.get('x_mm')}, {tf.get('y_mm')} mm | {len(z.get('zero_cmd', []))} |")
    print()
    worst = max((r.get("identity_err_max_mm", 0) for r in sp), default=0)
    print(f"항등식 확인: |틈 − (G0 − A − O − S − R − Y)| 최대 {worst} mm. "
          f"analyze.py의 틈과 차 최대 {max((r.get('gap_vs_analyze_max_mm', 0) for r in sp), default=0)} mm.\n")


def where_out():
    """2~4 cm 밖 표본이 있는 자리(cause.py c2)."""
    rows = load("cause_b.jsonl")
    if not rows:
        return
    print("## (B) 2~4 cm 밖 표본의 자리 (cause.py)\n")
    print("| 판 | 끝낸 가장자리 다리 | 다리 | 구간 | 벽 | 표본 | 2 cm 밑 | 4 cm 넘음 |")
    print("|---|---|---|---|---|---|---|---|")
    for r in rows:
        done = "; ".join(r["edge_end"]["edge_done_line"]) or "—"
        n = 0
        for k, v in r["c2"]["rows"].items():
            if v["lt2"] or v["gt4"]:
                leg, _, seg, wall = k.split("|")
                n += 1
                print(f"| {r['run']} | {done} | {leg} | {seg} | {wall} | {v['n']} | {v['lt2']} | {v['gt4']} |")
        if not n:
            print(f"| {r['run']} | {done} | 없음 | | | | | |")
    print()


def group_b():
    ana, zero = by_run(load("analysis_b.jsonl")), by_run(load("zero_b.jsonl"))
    where_out()
    split_tables("stub_split.jsonl", "(B) 기준 2 원인 가르기: edge 2 동쪽 벽 토막", ana, zero, "y")
    split_tables("stub_split_e1s.jsonl", "(B) 덧붙임: edge 1 남쪽 벽 표본(판을 본 뒤 더한 분석)", ana, zero, "x")


def fw_corr():
    """FollowWall이 건 보정(fw_corr_check.py)."""
    rows = load("fw_corr.jsonl")
    if not rows:
        return
    spot = lambda r: f"{r['leg']} {r['wall']}"  # noqa: E731
    tri = lambda v: "—" if not v else " / ".join(str(x) for x in v)  # noqa: E731
    why = lambda d: ", ".join(f"{k} {v}" for k, v in d.items()) or "없음"  # noqa: E731
    print("## (C) FollowWall이 건 보정 (fw_corr_check.py, mm, 벽 쪽이 +)\n")
    print("앞 = 그 다리의 CLEAN_SENT부터 토막 표본 앞까지, 토막 = 기준 2 표본 구간. 거부 사유는 scan · 지도 · 추정 자세로 다시 계산한 값이다.\n")
    print("### 벽 맞추기 성공 · 거부\n")
    print("| 판 | 자리 | 앞: 주기 | 앞: 거부(사유) | 앞: 초기화(때, 참 yaw, 사유, 직전 보정량) | 토막: 주기 | 토막: 거부 |")
    print("|---|---|---|---|---|---|---|")
    for r in rows:
        if "pre" not in r:
            print(f"| {r['run']} | {spot(r)} | 분석 실패: {r.get('error')} | | | | |")
            continue
        rs = "; ".join(f"{x['t']} s, {x['yaw_deg']}°, {x['why']}, {x['shift_before_mm']}" for x in r["pre"]["resets"]) or "없음"
        print(f"| {r['run']} | {spot(r)} | {r['pre']['n']} | {r['pre']['rejected']} ({why(r['pre']['rejected_why'])}) | {rs} "
              f"| {r['stub']['n']} | {r['stub']['rejected']} |")
    print()
    print("### 토막 안의 보정 (처음 / 평균 / 끝)\n")
    print("| 판 | 자리 | 잰 e | 거른 값 | 옮긴 양 | 필터 없이 e를 바로 썼다면(평균) | 옮긴 양이 0인 주기 | 마지막 초기화에서 토막까지 |")
    print("|---|---|---|---|---|---|---|---|")
    for r in rows:
        c = r.get("stub_corr")
        if not c:
            continue
        last = "초기화 없음" if c["last_reset_before_stub_s"] is None else f"{c['last_reset_before_stub_s']} s"
        print(f"| {r['run']} | {spot(r)} | {tri(c['e_mm'])} | {tri(c['filtered_mm'])} | {tri(c['shift_mm'])} "
              f"| {c['shift_if_no_filter_mean_mm']} | {c['shift_zero_cycles']} / {r['stub']['n']} | {last} |")
    print()
    print("### 돌기 시작 때의 추정 자세와 토막 결과\n")
    print("돌기 시작 = 토막 앞에서 제자리 회전이 아니면서 |w| ≥ 0.45 rad/s가 이어진 구간의 첫 주기. "
          "앞섬 = 추정 자세 − 참 자세의 진행 방향 성분(뒤처지면 −). 벗어남 = 기준 경로의 오른쪽(벽 쪽)이 +.\n")
    print("| 판 | 자리 | 돌기 시작 (x, y, yaw) | controller 추정 자세 앞섬 | 가장 새 AMCL 값 앞섬 | 그때 옮긴 양 "
          "| 돌면서 가장 안쪽(참) | 토막: 참 벗어남 평균 | 토막: controller가 본 추종 오차 평균 | 토막: 남은 보정(e − 옮긴 양) 평균 |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        t, c = r.get("turn_start"), r.get("stub_corr")
        if not t or not c:
            continue
        print(f"| {r['run']} | {spot(r)} | ({t['x']}, {t['y']}, {t['yaw_deg']}°) | {t['est_along_mm']} | {t['newest_amcl_along_mm']} "
              f"| {t['shift_mm']} | {t['most_inside_d_true_mm']} | {c['d_true_mm'][1]} | {c['track_err_mean_mm']} "
              f"| {c['uncorrected_mean_mm']} |")
    print()
    ok = [r["offline_check"] for r in rows if "offline_check" in r]
    if ok:
        rej = sum(r[k]["rejected"] for r in rows if "pre" in r for k in ("pre", "stub"))
        same = sum(r[k]["rejected_same_why_with_previous_scan"] for r in rows if "pre" in r for k in ("pre", "stub"))
        print(f"다시 계산한 값과 기록의 대조: 판정 일치 {sum(o['verdict_agrees'] for o in ok)} / {sum(o['of'] for o in ok)} 주기, "
              f"잰 거리가 기록과 같은 scan을 찾은 주기 {sum(o['seen_with_same_scan'] for o in ok)} / 성공 {sum(o['seen'] for o in ok)}, "
              f"그 주기들의 e 차 최대 {max(o['e_diff_max_mm'] for o in ok)} mm. "
              f"거부 {rej} 주기 가운데 바로 앞 scan으로도 사유가 같은 주기 {same}. "
              f"map → odom을 사이에 두지 못해 가까운 값을 쓴 횟수 {max(r.get('tf_not_bracketed', 0) for r in rows)}.\n")


def rtf():
    p = HERE / "rtf_runs.txt"
    if p.exists():
        print("## 실시간 비\n\n```")
        print(p.read_text(encoding="utf-8").strip())
        print("```")


if __name__ == "__main__":
    group_a()
    group_b()
    fw_corr()
    rtf()
