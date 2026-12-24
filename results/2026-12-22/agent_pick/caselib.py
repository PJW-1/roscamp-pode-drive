"""고르는 판의 후보(cases.yaml)를 그 판의 상자 자리에 맞춘다. pick.py와 hand_check.py가 함께 쓴다(ROS 없음).
PICK_CASES에 다른 파일을 주면 그 후보를 쓴다(results/2026-12-23/tight_spots)."""
import math
import os
from pathlib import Path

import yaml

CASES = yaml.safe_load(Path(os.environ.get("PICK_CASES") or Path(__file__).resolve().parent / "cases.yaml").read_text(encoding="utf-8"))["cases"]


def near_pose(said, want, gap_m=0.03, turn_rad=0.09):
    """로봇이 보고한 자세 said가 want인가(3 cm · 5도 안)."""
    return bool(said) and math.dist(said[:2], want[:2]) <= gap_m and abs(math.remainder(said[2] - want[2], math.tau)) <= turn_rad


def at_layout(case, boxes):
    """기준 상자(anchor)가 옮겨진 만큼 로봇 · 물체 · 손으로 짠 점의 x를 함께 옮긴다. boxes는 faultlib.layout_boxes의 값.
    판마다 상자가 몇 cm 움직여, 그대로 두면 로봇이 상자와 겹치는 배치가 있다."""
    if "anchor" not in case:
        return case
    box = boxes[case["anchor"]["box"]]
    dx = sum(x for x, _ in box) / len(box) - case["anchor"]["x"]

    def move(at):
        return [round(at[0] + dx, 3), *at[1:]]
    return {**case, "pose": move(case["pose"]), "objects": [{**o, "at": move(o["at"])} for o in case.get("objects") or []],
            "hand": [[tool, {**args, "x": round(args["x"] + dx, 3)} if "x" in args else args] for tool, args in case["hand"]]}
