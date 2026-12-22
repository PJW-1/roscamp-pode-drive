"""에이전트 칸 도구의 시험(ROS · 네트워크 없음): python -m pytest results/2026-12-23/agent_arm/test_arm.py"""
import hashlib
import json
import re
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
GZ = HERE.parents[1] / "2026-12-22" / "agent_gz"
sys.path[:0] = [str(HERE), str(GZ)]
import check_run  # noqa: E402
import compare  # noqa: E402

CREDIT = "error: BadRequestError: Error code: 400 - {'type': 'error', 'error': {'type': 'invalid_request_error', 'message': 'Your credit balance is too low to access the"
KEY = "error: AuthenticationError: Error code: 401 - {'type': 'error', 'error': {'type': 'authentication_error', 'message': 'invalid x-api-key'}}"


@pytest.mark.parametrize("handoff, pick, rc", [
    ("", {}, 0),
    (CREDIT, {}, 7),
    (KEY, {}, 7),
    ("timeout: no accepted action within 5.0 s", {}, 0),  # 룰이 이어받는다: 에이전트 칸의 결과로 센다
    ("error: OverloadedError: Error code: 529 - overloaded", {}, 0),
    ("", {"short": ["P1"]}, 4),
    ("", {"decisions": {"fake": 1, "llm": 2}}, 4),
    ("", {"usage": {"fake_calls": 1.0}}, 4),
])
def test_which_runs_count(tmp_path, handoff, pick, rc):
    rows = [{"t": 5.0, "out": "EventOut", "level": "INFO", "code": "AGENT_DECISION", "detail": "llm back_up {'distance_m': 0.1} in 2.10 s, calls 1: free behind", "robot": "pode1"}]
    if handoff:
        rows.append({"t": 9.0, "out": "EventOut", "level": "WARN", "code": "AGENT_HANDOFF", "detail": handoff[:200], "robot": "pode1"})
    (tmp_path / "fleet_record.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
    (tmp_path / "pick.json").write_text(json.dumps({"short": [], "decisions": {"llm": 1}, "usage": {"calls": 1.0, "fake_calls": 0.0}, **pick}))
    assert check_run.check(tmp_path)[0] == rc


def script_hash():
    """run.sh가 meta.txt에 적는 도구 해시와 같은 셈."""
    files = [f for f in sorted(GZ.glob("*.py")) if f.name != "compare.py"] + sorted(GZ.glob("*.sh")) + sorted(GZ.glob("*.yaml"))
    return hashlib.sha1(b"".join(f.read_bytes() for f in files)).hexdigest()[:10]


def test_the_tools_now_are_the_ones_declared_the_same_as_the_rule_arm():
    assert compare.SAME_SCRIPT == {script_hash(): "ea58c3ec8d"}


def test_only_the_declared_tool_change_is_let_through(tmp_path):
    def load(script):
        (tmp_path / "pick.json").write_text(json.dumps({"bad": [], "notes": [], "faults": [], "short": [], "run_contacts": {}, "run_held": {}, "run_held_before": {}, "decisions": {}, "usage": {}, "truth_gap_s": 0.0, "left_in_place": []}))
        (tmp_path / "verdict.json").write_text(json.dumps({"valid": True, "why": []}))
        (tmp_path / "meta.txt").write_text(f"GA1 kind A layout 1 arm agent gui false built b script {script} pick p cmp P1+P4 start x\n")
        return compare.load(tmp_path)["same"]
    now = next(iter(compare.SAME_SCRIPT))
    assert load(now) == load("ea58c3ec8d") != load("0123456789")


def test_run_sh_takes_the_key_folder_from_the_environment():
    text = (GZ / "run.sh").read_text(encoding="utf-8")
    assert "agent) export AGENT_RECOVERY=1 AGENT_ENV_DIR=${AGENT_ENV_DIR:-$TOP} ;;" in text
    assert 'agent_ready "${AGENT_ENV_DIR:-$TOP}"' in text and 'agent_env_dir: \\"$AGENT_ENV_DIR\\"' in text
    assert not re.search(r"ANTHROPIC_API_KEY=", text)
