"""표본 json들로 오차 표(tables.md)와 요약(summary.json)을 만든다.

    python3 tables.py [--headless NAME=FILE ...] [--gz FILE] [--real FILE] --md tables.md --json summary.json

오차 = 예측 - 실제. 거리는 표본 시각부터 조각 끝(SEGMENT_DONE)까지 달린 길이, 시간은 그 사이 초.
"""
from __future__ import annotations

import argparse
import gzip
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from eta_err import first_of_leg, markdown, stats, table  # noqa: E402


def load(path):
    opener = gzip.open if str(path).endswith(".gz") else open
    with opener(path, "rt", encoding="utf-8") as f:
        return json.load(f)


def nav(source):
    return lambda s: s["mode"] == "nav_goal" and s.get("source") == source


LONGER_M = 0.10  # 분석용 나눔: 경로가 직선보다 이만큼 넘게 긴 표본(돌아가는 길)
LEG_GROUPS = [("nav_goal, 경로 씀", nav("path")),
              ("nav_goal, 경로 씀, 경로가 직선보다 0.1 m 넘게 김", lambda s: nav("path")(s)
               and s["path_m"] - s["straight_m"] > LONGER_M),
              ("nav_goal, 경로 없음(직선)", nav("line")),
              ("follow_path", lambda s: s["mode"] == "follow_path"),
              ("retreat", lambda s: s["mode"] == "retreat")]
LEG_DIST = [("직선", "straight_m"), ("보고 경로", "path_m"), ("edge 꺾은선", "edge_m")]
LEG_TIME = [("직선 ETA", "straight_s"), ("leg_left ETA", "left_s")]

REC_GROUPS = [("nav_goal, Nav2 피드백 있음", lambda s: s["mode"] == "nav_goal"
               and s.get("nav2_m") is not None),
              ("nav_goal, plan 있음", lambda s: s["mode"] == "nav_goal"
               and s.get("plan_m") is not None),
              ("nav_goal, plan이 직선보다 0.1 m 넘게 김", lambda s: s["mode"] == "nav_goal"
               and s.get("plan_m") is not None and s["plan_m"] - s["straight_m"] > LONGER_M),
              ("nav_goal, Nav2 피드백이 직선보다 0.1 m 넘게 김", lambda s: s["mode"] == "nav_goal"
               and s.get("nav2_m") is not None and s["nav2_m"] - s["straight_m"] > LONGER_M),
              ("nav_goal 전부", lambda s: s["mode"] == "nav_goal"),
              ("follow_path", lambda s: s["mode"] == "follow_path"),
              ("retreat", lambda s: s["mode"] == "retreat")]
REC_DIST = [("직선", "straight_m"), ("Nav2 distance_remaining", "nav2_m"),
            ("bag plan(같은 검사)", "plan_m"), ("edge 꺾은선", "edge_m")]
REC_TIME = [("직선 ETA", "straight_s"), ("edge 꺾은선 ETA", "edge_s"), ("plan ETA", "plan_s")]


def block(title, samples, groups, dist, time, summary, key):
    rows_all = table(samples, groups, dist)
    rows_first = table(first_of_leg(samples), groups, dist)
    rows_end = table(samples, groups, dist, truth_key="driven_end_m")
    rows_time = table(samples, groups, time, truth_key="left_t")
    gaps = []
    for gname, pick in groups:
        st = stats([s["end_gap_m"] for s in first_of_leg(samples)
                    if pick(s) and s.get("end_gap_m") is not None])
        if st:
            gaps.append({"group": gname, "legs": st["n"], "predictor": "끝난 순간 끝 점까지", **st})
    summary[key] = {"all": rows_all, "leg_start": rows_first, "to_end_point": rows_end,
                    "end_gap": gaps, "time": rows_time}
    return [f"### {title}", "", "모든 표본(0.5 s마다):", "", markdown(rows_all), "",
            "조각이 처음 보인 표본만(조각 시작 무렵의 예측):", "", markdown(rows_first), "",
            "조각이 끝났다고 알린 순간(SEGMENT_DONE) 로봇과 조각 끝 점 사이 거리(조각마다 한 번):", "",
            markdown(gaps), "",
            "실제를 '달린 거리 + 끝난 순간 끝 점까지 거리'로 맞춘 오차(모든 표본):", "",
            markdown(rows_end), "",
            "시간(참고, 판정에 쓰지 않음):", "", markdown(rows_time, "s"), ""]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", action="append", default=[], metavar="NAME=FILE")
    ap.add_argument("--gz")
    ap.add_argument("--real")
    ap.add_argument("--md", type=Path, required=True)
    ap.add_argument("--json", type=Path, required=True)
    args = ap.parse_args()
    lines, summary = [], {}
    if args.headless:
        lines += ["## 머리 없는 세계", ""]
        for pair in args.headless:
            name, f = pair.split("=", 1)
            lines += block(f"머리 없는 세계 {name}", load(f)["samples"], LEG_GROUPS, LEG_DIST,
                           LEG_TIME, summary, f"headless/{name}")
    if args.gz:
        gz = load(args.gz)
        lines += ["## Gazebo", ""]
        for flag, pick in (("on", "_on"), ("off", "_off")):
            ss = [s for s in gz["leg_left"] if s["run"].endswith(pick)]
            lines += block(f"Gazebo leg_left 재생, clean_band_from_plan {flag}", ss, LEG_GROUPS,
                           LEG_DIST, LEG_TIME, summary, f"gz/leg_left/{flag}")
        lines += block("Gazebo 기록만으로 잰 표본(실물과 같은 방법, 달린 거리는 참 자세)",
                       gz["record"], REC_GROUPS, REC_DIST, REC_TIME, summary, "gz/record")
    if args.real:
        real = load(args.real)
        lines += ["## 실물", ""]
        lines += block("실물 기록(달린 거리는 관제가 받은 자세)", real["samples"], REC_GROUPS,
                       REC_DIST, REC_TIME, summary, "real/record")
    args.md.write_text("\n".join(lines) + "\n", encoding="utf-8")
    args.json.write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
