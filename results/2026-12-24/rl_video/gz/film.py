#!/usr/bin/env python3
"""천장 카메라로 위에서 본 화면을 녹화한다. film.py <파일.mp4>   끝내려면 TERM(파일을 닫는다).
exp/tight-spots-2026-12-23의 results/2026-12-24/two_pode/film.py를 가져와, 그림마다의 시뮬 시각을 <파일>.csv에 함께 적게 했다(판마다 자르는 clips.py가 쓴다).
카메라는 Gazebo의 물체라 로봇의 라이다 · 접촉에 들지 않는다(모양과 충돌이 없다)."""
import signal
import subprocess
import sys
import time

TOPIC, FPS, W, H = "/rl_video/ceiling", 10, 1280, 720
AT, HFOV = (1.0, 0.5, 2.2), 0.95  # 경기장 2.0 x 1.0 m의 가운데 위. 2.2 m에서 가로 2.26 m가 보인다
SDF = (f'<sdf version="1.9"><model name="ceiling_camera"><static>true</static><pose>{AT[0]} {AT[1]} {AT[2]} 0 1.5708 1.5708</pose>'
       f'<link name="link"><sensor name="cam" type="camera"><topic>{TOPIC}</topic><update_rate>{FPS}</update_rate><always_on>1</always_on>'
       f'<camera><horizontal_fov>{HFOV}</horizontal_fov><image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image>'
       '<clip><near>0.1</near><far>10</far></clip></camera></sensor></link></model></sdf>')
sys.path[:0] = ["/opt/ros/jazzy/opt/gz_transport_vendor/lib/python", "/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python"]


def main():
    import cv2
    import numpy as np
    from fleet_gz_sim.launch_parts import WORLD
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node
    req = 'sdf: "' + SDF.replace('"', '\\"') + '", name: "ceiling_camera"'
    got = subprocess.run(["gz", "service", "-s", f"/world/{WORLD}/create", "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
                          "--timeout", "5000", "--req", req], capture_output=True, text=True)
    print("camera", got.stdout.strip(), got.stderr.strip()[:200], flush=True)
    video = cv2.VideoWriter(sys.argv[1], cv2.VideoWriter_fourcc(*"mp4v"), FPS, (W, H))
    frames, stop = [], []
    node = Node()
    node.subscribe(Image, TOPIC, lambda m: frames.append((m.header.stamp.sec + m.header.stamp.nsec * 1e-9, m.width, m.height, m.data)))
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: stop.append(1))
    n = 0
    with open(sys.argv[1] + ".csv", "w") as stamps:
        while not stop or frames:
            if not frames:
                time.sleep(0.02)
                continue
            t, w, h, data = frames.pop(0)
            video.write(cv2.cvtColor(np.frombuffer(data, np.uint8).reshape(h, w, 3), cv2.COLOR_RGB2BGR))
            stamps.write(f"{t:.3f}\n")
            n += 1
    video.release()
    print(f"{n} frames", flush=True)


if __name__ == "__main__":
    main()
