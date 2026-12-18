"""주행 관제 실행 창의 판단. 창(tkinter)과 명령 실행에서 떨어진 순수 함수만 둔다.

ROS · tkinter를 import하지 않으므로 ROS 없이 시험한다(tools/run/test).
설계: docs/superpowers/specs/2026-12-18-fleet-launcher-design.md
"""
from __future__ import annotations

import ipaddress
import json
import re
import shlex
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

SESSION = "iponic-fleet"
WINDOW = "fleet"
ESTOP_PORT = 8100
NET_TIMEOUT_S = 15
START_TIMEOUT_S = 30
POLL_S = 2
SETTINGS_REL = ".config/iponic/fleet_launcher.json"   # 홈 기준

PODE_FAKES = "pode1 pode2 pode3"
PHODY_FAKES = "arm_left arm_right"   # 양팔은 함께(가짜 작업대 하나가 둘을 맡음)
PHONY_FAKES = "arm_ship"


@dataclass(frozen=True)
class Choice:
    """고른 실행 환경. *_mock이 참이면 목업, 거짓이면 실물."""
    pode_mock: bool = True
    phody_mock: bool = True
    phony_mock: bool = True
    server: str = ""


def launch_args(c: Choice) -> dict[str, str]:
    """estop_it.launch.py에 넘기는 가짜 장치 인자."""
    arms = [name for mock, name in ((c.phody_mock, PHODY_FAKES), (c.phony_mock, PHONY_FAKES)) if mock]
    return {
        "fake_robots": PODE_FAKES if c.pode_mock else "none",
        "fake_arms": " ".join(arms) or "none",
    }


def check_server(text: str) -> tuple[str | None, str | None]:
    """디스커버리 서버 주소 검사. (다듬은 값, 오류 글) 중 하나만 None이 아니다."""
    value = text.strip()
    if not value:
        return None, "디스커버리 서버 주소를 넣으세요(IP:포트)"
    if "," in value or ";" in value:
        return None, "디스커버리 서버 주소는 하나만 넣습니다"
    bad = (None, "디스커버리 서버 주소는 IP:포트 모양이어야 합니다")
    host, sep, port = value.rpartition(":")
    if not sep or not re.fullmatch(r"\d+\.\d+\.\d+\.\d+", host) or not port.isdigit():
        return bad
    try:
        ipaddress.IPv4Address(host)
    except ValueError:
        return bad
    if not 1 <= int(port) <= 65535:
        return bad
    return value, None


def resolve_workspace(env: Mapping[str, str], home: Path) -> tuple[Path, str | None]:
    """빌드된 작업 공간. IPONIC_WS가 있으면 그것, 없으면 ~/iponic_ws."""
    ws = Path(env["IPONIC_WS"]) if env.get("IPONIC_WS") else home / "iponic_ws"
    if not (ws / "install/setup.bash").is_file():
        return ws, f"주행 관제가 빌드되지 않았습니다({ws}에 install/setup.bash 없음)"
    return ws, None


def shell_command(repo: Path, ws: Path, c: Choice) -> str:
    """tmux 셸에 보낼 한 줄. 환경 준비가 실패하면 띄우지 않게 &&로 잇는다."""
    q = shlex.quote
    args = " ".join(q(f"{k}:={v}") for k, v in launch_args(c).items())
    return (f"export IPONIC_REPO={q(str(repo))} IPONIC_WS={q(str(ws))} FLEET_DS={q(c.server)} "
            "FLEET_DOMAIN_ID=6 FLEET_LOCAL=0 && source tools/run/pane_env.sh ros real && "
            f"ros2 launch iponic_bringup estop_it.launch.py {args}")


def default_server(repo: Path) -> str:
    """기본 서버 주소: tools/net/net_ds.sh의 DS_FLEET 값(통신 설정은 그 파일 한 곳). 없으면 빈 글."""
    try:
        text = (repo / "tools/net/net_ds.sh").read_text(encoding="utf-8")
    except OSError:
        return ""
    m = re.search(r"^DS_FLEET=(\S+)", text, re.MULTILINE)
    return m.group(1) if m else ""


def load_settings(path: Path, default_server: str) -> Choice:
    """마지막에 실행한 값. 파일이 없거나 칸이 이상하면 그 칸만 처음 값(목업 · 기본 주소)."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        data = None
    if not isinstance(data, dict):
        return Choice(server=default_server)

    def mock(key: str) -> bool:
        return data.get(key) != "real"

    server = data.get("server")
    return Choice(mock("pode"), mock("phody"), mock("phony"),
                  server if isinstance(server, str) else default_server)


def save_settings(path: Path, c: Choice) -> None:
    def kind(mock: bool) -> str:
        return "mock" if mock else "real"

    path.parent.mkdir(parents=True, exist_ok=True)
    data = {"pode": kind(c.pode_mock), "phody": kind(c.phody_mock), "phony": kind(c.phony_mock),
            "server": c.server}
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
