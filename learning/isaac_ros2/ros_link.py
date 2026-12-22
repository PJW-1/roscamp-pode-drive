"""Isaac Sim(Windows) <-> WSL ROS 2 연결에 함께 쓰는 것: Fast DDS 설정 파일과 환경 변수.

WSL이 NAT 모드라 멀티캐스트 찾기가 건너가지 않는다. 그래서 양쪽 설정 파일에 상대 IP를 적는다.
실물 로봇과 섞이지 않게 여기서 한 번에 막는다: 도메인은 DOMAINS만, 상대는 이 PC 안의 주소(WSL 가상 망)만.
WSL 쪽 셸 스크립트는 이 파일을 실행해 설정 파일을 만들고, 나온 줄을 setup.bash 뒤에 eval 한다:
    LINK=$(python3 ros_link.py <상대 IP> <도메인> <쓸 파일>) || exit 1
"""

import os
import shlex
import subprocess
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


DOMAINS = (88, 89)  # 이 폴더의 시험만 쓰는 도메인. 실물 로봇은 42 이하를 쓴다(fleet_gz_sim/isolation.py)
# 물려받으면 찾는 범위가 바뀌는 변수. 우리 값을 넣기 전에 모두 지운다
INHERITED = ("ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_LOCALHOST_ONLY",
             "FASTDDS_ENVIRONMENT_FILE", "FASTDDS_BUILTIN_TRANSPORTS")


def other_side() -> list[str]:
    """이 PC 안에서 상대가 될 수 있는 주소. Windows에서는 WSL의 주소, WSL에서는 Windows 호스트.
    WSL이 NAT일 때만 답한다: 다른 방식이면 WSL의 기본 경로가 이 PC가 아니라 집 · 학원 공유기다."""
    wsl = ["wsl", "-e"] if os.name == "nt" else []

    def ask(*command) -> list[str]:
        try:
            return subprocess.run([*wsl, *command], capture_output=True, text=True, timeout=30, check=True).stdout.split()
        except (OSError, subprocess.SubprocessError):
            return []

    if ask("wslinfo", "--networking-mode") != ["nat"]:
        return []
    if wsl:
        return ask("hostname", "-I")
    route = ask("ip", "-4", "route", "show", "default")  # default via <주소> dev eth0 ...
    return route[2:3] if route.count("default") == 1 and route[1:2] == ["via"] else []


def link_problems(domain, peer: str, allowed) -> list[str]:
    """이으면 안 되는 까닭들. 비어 있으면 된다."""
    found = []
    if str(domain) not in map(str, DOMAINS):
        found.append(f"domain {domain!r}: only {DOMAINS} are for these tests")
    if peer not in allowed:
        found.append(f"peer {peer!r} is not the other side of this PC's WSL network {list(allowed)}")
    return found


def require_link(domain, peer: str) -> None:
    found = link_problems(domain, peer, other_side())
    if found:
        raise SystemExit("ros_link refused:\n  " + "\n  ".join(found))


def wsl_env(domain, xml: str) -> dict[str, str]:
    return dict(RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE="SUBNET",
                FASTRTPS_DEFAULT_PROFILES_FILE=xml, FASTDDS_DEFAULT_PROFILES_FILE=xml)


def profile_problems(env, peer: str, xml: Path) -> list[str]:
    """fleet.launch.py용: 환경이 이번 판에 ros_link가 넣은 그대로이고 설정 파일도 그 내용인지."""
    found = [f"{k}={env.get(k, '')!r}, expected {v!r}" for k, v in wsl_env(env.get("ROS_DOMAIN_ID"), str(xml)).items()
             if env.get(k) != v]
    if not xml.is_file() or xml.read_text(encoding="utf-8") != PROFILE.format(peer=peer, transport="", use_transport=""):
        found.append(f"{xml} is not the file ros_link writes for peer {peer}")
    return found


def ros_env(out: Path, peer: str, domain: int) -> None:
    """Isaac에 딸린 Jazzy 라이브러리와 Fast DDS 설정을 Isaac Sim을 띄우기 전에 넣는다."""
    require_link(domain, peer)
    out.mkdir(parents=True, exist_ok=True)
    xml = out / "fastdds_isaac.xml"
    xml.write_text(PROFILE.format(peer=peer, **SMALL), encoding="utf-8")
    for name in INHERITED:
        os.environ.pop(name, None)
    os.environ.update(ROS_DISTRO="jazzy", RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_DOMAIN_ID=str(domain),
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(xml), FASTDDS_DEFAULT_PROFILES_FILE=str(xml))
    os.environ["PATH"] += os.pathsep + str(EXTS / "isaacsim.ros2.core/jazzy/lib")


if __name__ == "__main__":
    peer, domain, xml = sys.argv[1:]
    require_link(domain, peer)
    Path(xml).write_text(PROFILE.format(peer=peer, transport="", use_transport=""), encoding="utf-8")
    print("unset " + " ".join(INHERITED))
    for key, value in wsl_env(domain, xml).items():
        print(f"export {key}={shlex.quote(value)}")
