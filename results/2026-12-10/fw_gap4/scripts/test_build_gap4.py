"""build_gap4.sh 시험: 빌드가 성공했을 때만 빌드 기록(built_commit.txt, built_dirty.txt)을 남긴다.
진짜 build_gap4.sh가 /opt/ros/jazzy/setup.bash를 고정으로 읽으므로 Jazzy가 없는 PC에서는 건너뛴다(사슬은 Jazzy를 먼저 읽어 건너뛰지 않는다).

가짜 colcon(PATH 앞)과 빈 겹쳐 쓰기 설치(가짜 HOME)로 돌린다. 작업 트리 W는 이 저장소다.
"""
import os
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
SCRIPT = HERE / "build_gap4.sh"


def _run(tmp_path: Path, colcon_rc: int, before: str | None = None, overlays=True) -> tuple[int, Path]:
    home = tmp_path / "home"
    for sub in ("pinky_pro/install", "ros2_ws/install"):
        (home / sub).mkdir(parents=True, exist_ok=True)
        if overlays:
            (home / sub / "local_setup.bash").write_text("", encoding="utf-8")
    fake = tmp_path / "bin"
    fake.mkdir(exist_ok=True)
    # 가짜 colcon이 불렸는지 표시를 남긴다(진짜 colcon이 잡히면 시험이 틀린다)
    (fake / "colcon").write_text(f"#!/bin/sh\ntouch '{tmp_path}/fake_colcon_ran'\nexit {colcon_rc}\n",
                                 encoding="utf-8")
    (fake / "colcon").chmod(0o755)
    b = tmp_path / "b"
    b.mkdir(exist_ok=True)
    if before is not None:
        (b / "built_commit.txt").write_text(before, encoding="utf-8")
        (b / "built_dirty.txt").write_text("", encoding="utf-8")
    env = {**os.environ, "HOME": str(home), "W": str(REPO), "B": str(b),
           "PATH": f"{fake}:{os.environ['PATH']}"}
    rc = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=120).returncode
    return rc, b


def _rgit(*args: str) -> str:
    """빌드 스크립트와 같은 길(env_gap4.sh의 rgit)로 작업 트리의 git을 읽는다(윈도에서 만든 작업 트리도)."""
    cmd = f'source "{HERE / "env_gap4.sh"}"\nrgit "$0" "$@"'
    return subprocess.run(["bash", "-c", cmd, str(REPO), *args], capture_output=True, text=True,
                          check=True).stdout


def _head() -> str:
    return _rgit("rev-parse", "HEAD").strip()


@pytest.mark.skipif(not Path("/opt/ros/jazzy/setup.bash").exists(), reason="ROS 2 Jazzy 없음")
def test_failed_build_leaves_no_record(tmp_path):
    rc, b = _run(tmp_path, colcon_rc=1, before=_head() + "\n")
    assert rc != 0
    assert (tmp_path / "fake_colcon_ran").exists()
    assert not (b / "built_commit.txt").exists()
    assert not (b / "built_dirty.txt").exists()


@pytest.mark.skipif(not Path("/opt/ros/jazzy/setup.bash").exists(), reason="ROS 2 Jazzy 없음")
def test_failed_setup_leaves_no_record(tmp_path):
    rc, b = _run(tmp_path, colcon_rc=0, before=_head() + "\n", overlays=False)
    assert rc != 0
    assert not (tmp_path / "fake_colcon_ran").exists()
    assert not (b / "built_commit.txt").exists()
    assert not (b / "built_dirty.txt").exists()


@pytest.mark.skipif(not Path("/opt/ros/jazzy/setup.bash").exists(), reason="ROS 2 Jazzy 없음")
def test_successful_build_records_head(tmp_path):
    rc, b = _run(tmp_path, colcon_rc=0)
    assert rc == 0
    assert (tmp_path / "fake_colcon_ran").exists()
    assert (b / "built_commit.txt").read_text(encoding="utf-8").strip() == _head()
    status = _rgit("status", "--porcelain")
    assert (b / "built_dirty.txt").read_text(encoding="utf-8") == status
    assert not list(b.glob("*.tmp"))


def test_chain_runs_the_repo_build_script():
    """사슬은 복사본($B/build.sh)이 아니라 저장소의 build_gap4.sh를 돌린다(복사본이 낡아도 고침이 빠지지 않게)."""
    chain = (HERE / "chain_gap4.sh").read_text(encoding="utf-8")
    assert '"$HERE/build_gap4.sh"' in chain
    assert "$B/build.sh" not in chain
