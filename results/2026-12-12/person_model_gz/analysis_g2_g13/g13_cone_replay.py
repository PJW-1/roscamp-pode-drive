#!/usr/bin/env python3
"""G13 되풀이(12-12 26칸 p_leave_rpp 판 2)를 카메라 원뿔로 다시 셈(헤드리스 · 문서만, Gazebo 안 씀).
  g13_cone_replay.py           # 저장소 맨 위에서
비전 대역(pode_avoidance vision_cone.py, 기본 fov 70° · range 1.0 m)과 같은 함수로, 판 기록의 참 자세(대역도 sim/truth를 씀)와
사람 자리 · 반지름에서 대역이 낼 감지 점을 셈한다. 그 점과 그때 Nav2 길(폭 corridor 0.12 + plan_bend 0.15 = 0.27)의 옆 거리,
곧은 줄(폭 0.12)의 옆 거리를 함께 적는다. pode_fsm은 몸 틀 감지를 AMCL 자세로 지도 틀에 옮기므로 로그 자리와 1 ~ 4 cm 다를 수 있다.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path[:0] = [str(REPO / "tools" / "person_model_gz"), str(REPO / "pode" / "pode_avoidance")]
import person_judge as pj  # noqa: E402
from pode_avoidance.vision_cone import Disc, in_cone, make_cone, nearest_point, nearest_seen  # noqa: E402

TRIAL = REPO / "results/2026-12-12/person_model_gz/p_leave_rpp/trial_2.json"
FOV_DEG, RANGE_M, STEP_M = 70.0, 1.0, 0.02   # vision_stand_in.py 기본값(fov_deg, range_m, step_m)
NAV2_WIDTH, STRAIGHT_WIDTH = 0.27, 0.12       # person_watch.py corridor_m 0.12 + plan_bend_m 0.15, 곧은 줄은 corridor_m
TIMES = (1.64, 4.6, 6.84, 7.34, 7.39, 7.9, 7.94, 8.51, 8.54, 9.1, 9.15, 9.2, 9.25, 9.3, 9.5, 10.0, 10.5)


def main():
    rec = json.loads(TRIAL.read_text(encoding="utf-8"))
    t0, rows = rec["t0"], pj.truth(rec)
    radius = float(rec["object"]["size"][0])   # 원기둥 반지름(movers.py가 size[0]을 <radius>로 씀)
    cone = make_cone(FOV_DEG, RANGE_M)
    first = pj.first(rec, "PERSON_STOP")
    straight = [pj.pose_at(rows, first[0])[1:3], tuple(rec["goal"][:2])]
    half = math.degrees(cone.fov_rad / 2.0)
    print(f"사람 원기둥 반지름 {radius} m, 카메라 시야 {FOV_DEG}°(반각 {half:.1f}°), 거리 {RANGE_M} m\n")
    print("| t(s, 다리 시작부터) | 로그 | 로봇 참 자세(x, y, 방향°) | 사람 가운데 방위° | 원기둥 반각° | 대역 감지 점 | 고른 점 | "
          f"점 ↔ Nav2 길(≤ {NAV2_WIDTH}이면 섬) | 점 ↔ 곧은 줄(≤ {STRAIGHT_WIDTH}이면 막힘) | 길 따라 앞 |")
    print("|---|---|---|---|---|---|---|---|---|---|")
    logs = {round(l[0] - t0, 2): l[2].split(" kind=")[0] for l in rec["logs"]}
    for rel in TIMES:
        t = t0 + rel
        r = pj.pose_at(rows, t)
        pose = (r[1], r[2], r[3])
        o = pj.object_at(rec, t)
        disc = Disc(o[0], o[1], radius)
        dist = math.dist(o, pose[:2])
        bearing = math.degrees(math.atan2(o[1] - pose[1], o[0] - pose[0]) - pose[2])
        bearing = (bearing + 180.0) % 360.0 - 180.0
        spread = math.degrees(math.asin(min(1.0, radius / dist)))
        point = nearest_seen(disc, pose, cone, STEP_M)
        head = f"| {rel:.2f} | {logs.get(rel, '')} | ({pose[0]:.3f}, {pose[1]:.3f}, {math.degrees(pose[2]):.1f}) | {bearing:.1f} | {spread:.1f} |"
        if point is None:
            print(head + " 안 보임 | - | - | - | - |")
            continue
        how = "가장 가까운 점" if in_cone(nearest_point(disc, pose[:2]), pose, cone) else "가장자리(가장 가까운 점이 시야 밖)"
        line = pj.plan_at(rec, t)
        s, off = pj.project(line, point)
        along = s - pj.project(line, pose[:2])[0]
        print(head + f" ({point[0]:.3f}, {point[1]:.3f}) | {how} | {off:.3f} | {pj.project(straight, point)[1]:.3f} | {along:.3f} |")


if __name__ == "__main__":
    main()
