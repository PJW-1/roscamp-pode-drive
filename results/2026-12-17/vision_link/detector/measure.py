#!/usr/bin/env python3
"""vision/detections · vision/boxes의 주기와 늦음, 검출 · 카메라 프로세스의 CPU · 메모리, GPU를 잰다.

    ROS_DOMAIN_ID=71 python3 measure.py <초> pode1 [pode2 ...]
"""

import collections
import json
import statistics
import subprocess
import sys
import time

import psutil
import rclpy
from pode_vision.detector import OUT_QOS, seconds
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from vision_msgs.msg import Detection2DArray, Detection3DArray


def processes(names):
    out = {}
    for p in psutil.process_iter(["cmdline"]):
        line = " ".join(p.info["cmdline"] or [])
        for what in ("camera_rx", "detector"):
            for ns in names:
                if f"lib/pode_vision/{what}" in line and f"__ns:=/{ns}" in line:
                    out[f"{what} {ns}"] = p
    return out


def gpu():
    text = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits"],
                          capture_output=True, text=True).stdout
    return [float(v) for v in text.split(",")]


def main():
    limit, names = float(sys.argv[1]), sys.argv[2:]
    rclpy.init()
    node = rclpy.create_node("measure")
    at, late, kinds = collections.defaultdict(list), collections.defaultdict(list), collections.Counter()

    def on(topic, ns):
        def callback(m):
            at[topic, ns].append(time.monotonic())
            if topic == "boxes":
                late[ns].append(time.time() - seconds(m.header.stamp))
            elif topic == "detections":
                kinds.update(d.results[0].hypothesis.class_id for d in m.detections)
        return callback

    for ns in names:
        node.create_subscription(Detection3DArray, f"/{ns}/vision/detections", on("detections", ns), OUT_QOS)
        node.create_subscription(Detection2DArray, f"/{ns}/vision/boxes", on("boxes", ns), OUT_QOS)
        # 영상과 같은 때 나가는 작은 토픽: 받은 영상 수를 큰 영상을 받지 않고 센다
        node.create_subscription(CameraInfo, f"/{ns}/camera/camera_info", on("frames", ns), qos_profile_sensor_data)
    procs = processes(names)
    for p in procs.values():
        p.cpu_percent()
    psutil.cpu_percent()
    start, gpus, next_gpu = time.monotonic(), [], 0.0
    while time.monotonic() - start < limit:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() > next_gpu:
            next_gpu = time.monotonic() + 2.0
            gpus.append(gpu())
    out = {"seconds": limit, "pc_cpu_all_pct": psutil.cpu_percent(), "cores": psutil.cpu_count(), "load": psutil.getloadavg()[0],
           "gpu_util_pct": round(statistics.mean(g[0] for g in gpus), 1), "gpu_mem_mb": gpus[-1][1], "kinds": dict(kinds)}
    for name, p in sorted(procs.items()):
        out[name] = {"cpu_pct_of_one_core": round(p.cpu_percent(), 1), "rss_mb": round(p.memory_info().rss / 1e6)}
    for (topic, ns), t in sorted(at.items()):
        gaps = [b - a for a, b in zip(t, t[1:])]
        out[f"{topic} {ns}"] = {"hz": round(len(gaps) / (t[-1] - t[0]), 2), "gap_max_ms": round(max(gaps) * 1e3),
                                "gap_p99_ms": round(sorted(gaps)[int(len(gaps) * 0.99)] * 1e3)}
    for ns, v in sorted(late.items()):
        out[f"boxes_after_image_ms {ns}"] = {"median": round(statistics.median(v) * 1e3),
                                             "p99": round(sorted(v)[int(len(v) * 0.99)] * 1e3)}
    print(json.dumps(out, ensure_ascii=False, indent=1))


if __name__ == "__main__":
    main()
