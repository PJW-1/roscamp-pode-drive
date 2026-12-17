#!/usr/bin/env python3
"""실물 bag의 비용 지도 위에서 NavFn과 Smac 2D(비용 벌점 2 · 4 · 8) 길을 같은 시작 · 목표로 짜고 길과 지도를 남긴다.

results/2026-12-16/plan_fail_retry/cause/replay_planner.py를 그대로 불러 쓴다. planner_server 하나에 계획기를
모두 올려 같은 비용 지도를 본다. 비용 지도는 시연 프로필(demo_1214.conf) 그대로다: 장애물 층 · 금지 구역 · 다른 로봇 층
(청소 로봇 자리는 PC bag의 state). 길 · 지도는 <결과 폴더>/paths.npz, 셈은 judge.py가 한다.
사용: ROS_DOMAIN_ID=<빈 도메인> replay_paths.py <로봇> <bag> <PC bag> <launch 로그> <지도 yaml> <keepout yaml> <결과 폴더>
"""
import copy
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
sys.path.insert(0, str(REPO / "results/2026-12-16/plan_fail_retry/cause"))
sys.path.insert(0, str(REPO / "tools/real_pode"))
sys.path.insert(0, str(REPO / "pode/pode_nav_config/launch"))
import replay_planner as rp  # noqa: E402
import rosbag2_py  # noqa: E402
import yaml  # noqa: E402
from make_params import SMAC2D, SMAC2D_PLUGIN  # noqa: E402
from pode_nav_params import with_avoidance, with_peers  # noqa: E402

CLEANER = "pode2"

# 이름: cost_travel_multiplier(None이면 NavFn). NavFn은 칸 비용을 (50 + 0.8 c) / 50으로 세므로 벌점 4.03과 같다
PLANNERS = {"GridBased": None, "smac2": 2.0, "smac4": 4.0, "smac8": 8.0}

rp.VARIANTS = ("base",)
_params_for = rp.params_for


def params_for(variant, nav2, keepout):
    out = _params_for(variant, nav2, keepout)
    data = {n: {n: {"ros__parameters": copy.deepcopy(out[f"/replay/{variant}/global_costmap/global_costmap"]["ros__parameters"])}}
            for n in ("global_costmap", "local_costmap")}
    avoidance = yaml.safe_load((REPO / "pode/pode_avoidance/params/avoidance.yaml").read_text())
    with_peers(data, avoidance)
    glob = yaml.safe_dump(data["global_costmap"]["global_costmap"]).replace("<robot_namespace>", f"/{rp.ROBOT}")
    out[f"/replay/{variant}/global_costmap/global_costmap"] = yaml.safe_load(glob)
    p = out[f"/replay/{variant}/planner_server"]["ros__parameters"]
    navfn = p["GridBased"]
    for name, k in PLANNERS.items():
        if k is not None:
            p[name] = {"plugin": SMAC2D_PLUGIN, **copy.deepcopy(SMAC2D), "cost_travel_multiplier": k,
                       "tolerance": navfn["tolerance"], "allow_unknown": navfn["allow_unknown"]}
    p["planner_plugins"] = list(PLANNERS)
    return out


def plan(node, planner, start, goal):
    """(오류 코드, 길 N×2, 요청부터 답까지 벽시계 ms). 오류 0이면 길이 있다.
    planning_time은 100 Hz 재생 시계로 재어 10 ms 단위라 쓰지 않는다."""
    began = time.perf_counter()
    g = rp.ComputePathToPose.Goal(goal=node._at(goal), start=node._at(start), planner_id=planner, use_start=True)
    handle = rp.wait(node.ask["base"].send_goal_async(g))
    res = rp.wait(handle.get_result_async()) if handle is not None and handle.accepted else None
    if res is None:
        return -1, None, 0.0
    ms = (time.perf_counter() - began) * 1e3
    r = res.result
    xy = np.array([(p.pose.position.x, p.pose.position.y) for p in r.path.poses], dtype=np.float32)
    code = 0 if res.status == 4 and len(xy) else (r.error_code or -2)
    return code, (xy if code == 0 else None), ms


def ask_all(node, events, out):
    rows, keep, names = [], {}, list(PLANNERS)
    for k, (t, kind, goal) in enumerate(events):
        while node.now_s() < t:
            time.sleep(0.005)
        pose = node.pose()
        if pose is None or "base" not in node.grid:
            print(f"{t:.2f}: no pose or costmap, skipped", flush=True)
            continue
        row = dict(i=k, kind=kind, t=f"{t:.2f}", late_s=f"{node.now_s() - t:.2f}", x=f"{pose[0]:.3f}", y=f"{pose[1]:.3f}",
                   goal_x=f"{goal[0]:.3f}", goal_y=f"{goal[1]:.3f}")
        for name in names[k % len(names):] + names[:k % len(names)]:  # 먼저 묻는 계획기를 돌려 가며 바꾼다
            end = time.monotonic() + rp.ASK_S
            while True:
                code, xy, ms = plan(node, name, pose[:2], goal)
                if code != 207 or time.monotonic() > end:
                    break
            row[f"code_{name}"], row[f"ms_{name}"] = code, f"{ms:.1f}"
            if xy is not None:
                keep[f"{k}_{name}"] = xy
        m = node.grid["base"]
        keep[f"{k}_grid"] = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        keep["geometry"] = np.array([m.info.resolution, m.info.origin.position.x, m.info.origin.position.y])
        if kind == "fail":  # 실물 트리처럼 실패 뒤 전역 코스트맵을 비운다
            node.clear["base"].call_async(rp.ClearEntireCostmap.Request())
        order = ["i", "kind", "t", "late_s", "x", "y", "goal_x", "goal_y"] + [f"{a}_{n}" for n in names for a in ("code", "ms")]
        rows.append({c: row[c] for c in order})
        print(rows[-1], flush=True)
    np.savez_compressed(os.path.join(out, "paths.npz"), **keep)
    return rows


def merged(robot_bag, pc_bag, out):
    """로봇 bag의 tf · scan · plan과 PC bag의 청소 로봇 state를 받은 시각 그대로 한 bag으로."""
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=out, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    msgs, n = [], 0
    for bag, topics in ((robot_bag, [f"/{rp.ROBOT}/{t}" for t in ("tf", "tf_static", "scan", "plan")]),
                        (pc_bag, [f"/{CLEANER}/state"])):
        r = rp.reader_of(bag)
        for t in r.get_all_topics_and_types():
            if t.name in topics:
                w.create_topic(rosbag2_py.TopicMetadata(id=n, name=t.name, type=t.type, serialization_format="cdr",
                                                        offered_qos_profiles=t.offered_qos_profiles))
                n += 1
        r.set_filter(rosbag2_py.StorageFilter(topics=topics))
        while r.has_next():
            msgs.append(r.read_next())
    for topic, raw, at in sorted(msgs, key=lambda m: m[2]):
        w.write(topic, raw, at)
    w.close()
    return out


class Popen(rp.subprocess.Popen):
    """bag play에 청소 로봇 state를 더한다."""

    def __init__(self, cmd, **kwargs):
        super().__init__([*cmd, f"/{CLEANER}/state"] if "play" in cmd else cmd, **kwargs)


_pose = rp.Asker.pose


def late_pose(node):
    """처음 tf를 본 뒤 5 s는 아직 없는 것으로 답한다: planner가 /clock을 받기 전에 켜면 시계가 0에서 뛰어 tf 기다림이 바로 끝난다."""
    got = _pose(node)
    if got is None:
        return None
    node.seen_tf = getattr(node, "seen_tf", time.monotonic())
    return got if time.monotonic() - node.seen_tf > 5.0 else None


rp.Asker.pose, rp.params_for, rp.ask_all = late_pose, params_for, ask_all
if __name__ == "__main__":
    rp.ROBOT, robot_bag, pc_bag, log, map_yaml, keep_yaml, out_dir = sys.argv[1:8]
    rp.subprocess = type(sys)("subprocess")
    rp.subprocess.__dict__.update(subprocess.__dict__)
    rp.subprocess.Popen = Popen
    peers = subprocess.Popen([sys.executable, "-c", "from pode_peer_obstacles.node import main; main()", "--ros-args",
                              "-r", f"__ns:=/{rp.ROBOT}", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static", "-p", "use_sim_time:=true",
                              "-p", f"robot_id:={rp.ROBOT}", "-p", f"robots:={CLEANER},{rp.ROBOT}"])
    sys.argv[1:] = [merged(robot_bag, pc_bag, f"{out_dir}/bag"), log, str(REPO / "pode/pode_nav_config/params/nav2_params.yaml"),
                    map_yaml, keep_yaml, out_dir]
    try:
        rp.main()
    finally:
        peers.terminate()
