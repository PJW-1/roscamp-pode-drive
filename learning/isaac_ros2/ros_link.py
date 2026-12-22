"""Isaac Sim(Windows) <-> WSL ROS 2 연결에 함께 쓰는 것: Fast DDS 설정 파일과 환경 변수.

WSL이 NAT 모드라 멀티캐스트 찾기가 건너가지 않는다. 그래서 양쪽 설정 파일에 상대 IP를 적는다.
WSL 쪽 셸 스크립트는 이 파일을 실행해 설정 파일만 만든다: python3 ros_link.py <상대 IP> <쓸 파일>
"""

import os
import sys
from pathlib import Path

EXTS = Path(sys.executable).parent.parent / "Lib/site-packages/isaacsim/exts"
PROFILE = """<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com">{transport}
  <participant profile_name="peer_{peer}" is_default_profile="true">
    <rtps>
      <builtin>
        <initialPeersList>
          <locator><udpv4><address>{peer}</address></udpv4></locator>
        </initialPeersList>
      </builtin>{use_transport}
    </rtps>
  </participant>
</profiles>
"""
# Windows에서 내보내는 쪽: 한 조각을 1400바이트로 막는다. scan(약 1.5 kB)이 IP 단에서 쪼개지면 WSL로 건너오다
# best effort 구독(Nav2 costmap · AMCL도 같음)에서 3분의 1까지 사라졌다. DDS가 쪼개면 빠짐이 없다(README.md)
SMALL = dict(
    transport="""
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>small_udp</transport_id><type>UDPv4</type><maxMessageSize>1400</maxMessageSize>
    </transport_descriptor>
  </transport_descriptors>""",
    use_transport="""
      <userTransports><transport_id>small_udp</transport_id></userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>""")


def ros_env(out: Path, peer: str, domain: int) -> None:
    """Isaac에 딸린 Jazzy 라이브러리와 Fast DDS 설정을 Isaac Sim을 띄우기 전에 넣는다."""
    out.mkdir(parents=True, exist_ok=True)
    xml = out / "fastdds_isaac.xml"
    xml.write_text(PROFILE.format(peer=peer, **SMALL), encoding="utf-8")
    os.environ.update(ROS_DISTRO="jazzy", RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_DOMAIN_ID=str(domain),
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(xml), FASTDDS_DEFAULT_PROFILES_FILE=str(xml))
    os.environ["PATH"] += os.pathsep + str(EXTS / "isaacsim.ros2.core/jazzy/lib")


if __name__ == "__main__":
    Path(sys.argv[2]).write_text(PROFILE.format(peer=sys.argv[1], transport="", use_transport=""), encoding="utf-8")
