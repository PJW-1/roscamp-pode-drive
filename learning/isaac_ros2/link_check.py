"""Isaac Sim(Windows) <-> WSL ROS 2 연결 확인 (6단계 첫 일).

화면 없이 Isaac Sim을 띄워 /clock(rosgraph_msgs/Clock)을 내보내고 /cmd_vel(geometry_msgs/Twist)을 받는다.
WSL이 NAT 모드라 멀티캐스트 찾기가 건너가지 않으므로, Fast DDS 설정 파일에 WSL 쪽 IP를 직접 적는다.

    python link_check.py --peer <WSL eth0 IP> --domain 88 --seconds 90 --out <폴더>

결과: <out>/isaac_side.json (받은 /cmd_vel 값, 걸린 시간). 못 받으면 종료 코드 1. WSL 쪽은 wsl_side.sh가 맡는다.
"""

import argparse
import json
import os
import sys
import time
from pathlib import Path

SENT_X, SENT_Z = 0.05, 0.3  # wsl_side.sh가 /cmd_vel로 보내는 값
EXTS = Path(sys.executable).parent.parent / "Lib/site-packages/isaacsim/exts"
PROFILE = """<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com">
  <participant profile_name="peer_{peer}" is_default_profile="true">
    <rtps>
      <builtin>
        <initialPeersList>
          <locator><udpv4><address>{peer}</address></udpv4></locator>
        </initialPeersList>
      </builtin>
    </rtps>
  </participant>
</profiles>
"""


def args():
    p = argparse.ArgumentParser()
    p.add_argument("--peer", required=True, help="WSL eth0 IP (ip -4 addr show eth0)")
    p.add_argument("--domain", type=int, default=88)
    p.add_argument("--seconds", type=float, default=90.0)
    p.add_argument("--out", type=Path, required=True)
    return p.parse_args()


def ros_env(a) -> None:
    """Isaac에 딸린 Jazzy 라이브러리와 Fast DDS 설정을 Isaac Sim을 띄우기 전에 넣는다."""
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "isaac_side.json").unlink(missing_ok=True)  # 앞 판의 성공 기록이 남지 않게
    xml = a.out / "fastdds_isaac.xml"
    xml.write_text(PROFILE.format(peer=a.peer), encoding="utf-8")
    os.environ.update(ROS_DISTRO="jazzy", RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_DOMAIN_ID=str(a.domain),
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(xml), FASTDDS_DEFAULT_PROFILES_FILE=str(xml))
    os.environ["PATH"] += os.pathsep + str(EXTS / "isaacsim.ros2.core/jazzy/lib")


def main():
    a = args()
    ros_env(a)
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True})
    from isaacsim.core.utils.extensions import enable_extension

    enable_extension("isaacsim.ros2.bridge")
    app.update()
    import omni.graph.core as og
    import omni.timeline

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": "/LinkCheck", "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
                ("Twist", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
            ],
            keys.CONNECT: [
                ("Tick.outputs:tick", "Clock.inputs:execIn"),
                ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
                ("Tick.outputs:tick", "Twist.inputs:execIn"),
            ],
            keys.SET_VALUES: [("Twist.inputs:topicName", "cmd_vel")],
        },
    )
    omni.timeline.get_timeline_interface().play()
    lin = og.Controller.attribute("/LinkCheck/Twist.outputs:linearVelocity")
    ang = og.Controller.attribute("/LinkCheck/Twist.outputs:angularVelocity")
    t0, got = time.time(), None
    print(f"[link_check] publishing /clock on domain {a.domain}, peer {a.peer} at {time.strftime('%H:%M:%S')}", flush=True)
    while time.time() - t0 < a.seconds:
        app.update()
        v, w = list(lin.get()), list(ang.get())
        # wsl_side.sh가 보내는 값(x 0.05, z 0.3)일 때만 받은 것으로 친다: 같은 도메인의 다른 발행자를 잘못 세지 않게
        if got is None and abs(v[0] - SENT_X) < 1e-6 and abs(w[2] - SENT_Z) < 1e-6:
            got = dict(after_s=round(time.time() - t0, 1), at=time.strftime("%H:%M:%S"), linear=v, angular=w)
            print(f"[link_check] got /cmd_vel {got}", flush=True)
    (a.out / "isaac_side.json").write_text(json.dumps(dict(domain=a.domain, peer=a.peer, seconds=a.seconds, cmd_vel=got), indent=1))
    print(f"[link_check] done, cmd_vel={'received' if got else 'NOT received'}", flush=True)
    app.close(exit_code=0 if got else 1)


if __name__ == "__main__":
    main()
