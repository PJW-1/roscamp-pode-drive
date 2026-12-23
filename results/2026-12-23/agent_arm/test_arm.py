"""에이전트 칸 도구의 시험(ROS · 네트워크 없음): python -m pytest results/2026-12-23/agent_arm/test_arm.py"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
GZ = HERE.parents[1] / "2026-12-22" / "agent_gz"
sys.path[:0] = [str(HERE), str(GZ)]
import check_run  # noqa: E402
import compare  # noqa: E402

# 12-23에 거절되는 키로 받은 진짜 글. 크레딧 거절은 같은 꼴의 400으로 본다(아직 받아 보지 못했다)
KEY = "error: AuthenticationError: 401 invalid x-api-key (request_id: req_x, path: /v1/messages, type: authentication_error)"
CREDIT = "error: BadRequestError: 400 Your credit balance is too low to access the Anthropic API. (request_id: req_x, path: /v1/messages, type: invalid_request_error)"


@pytest.mark.parametrize("handoff, pick, rc", [
    ("", {}, 0),
    (CREDIT, {}, 7),
    (KEY, {}, 7),
    ("timeout: no accepted action within 5.0 s", {}, 0),  # 룰이 이어받는다: 에이전트 칸의 결과로 센다
    ("error: OverloadedError: 529 Overloaded (request_id: req_x)", {}, 0),
    ("error: RateLimitError: 429 rate limited", {}, 0),
    ("error: BadRequestError: Error code: 400 - {'type': 'error', 'error': {'type': 'invalid_request_error', 'message': 'long text cut", {}, 7),  # 문구가 잘려도 번호로 안다
    ("no_action: the shelf shows credit balance and error code: 403", {}, 0),  # 모델이 쓴 글은 거절이 아니다
    ("", {"short": ["P1"]}, 0),  # 고장이 덜 들어간 판도 센다(README 8절)
    ("", {"decisions": {"fake": 1, "llm": 2}}, 7),
    ("", {"usage": {"fake_calls": 1.0}, "short": ["P1"]}, 7),
])
def test_which_runs_count(tmp_path, handoff, pick, rc):
    rows = [{"t": 5.0, "out": "EventOut", "level": "INFO", "code": "AGENT_DECISION", "detail": "llm back_up {'distance_m': 0.1} in 2.10 s, calls 1: free behind", "robot": "pode1"}]
    if handoff:
        rows.append({"t": 9.0, "out": "EventOut", "level": "WARN", "code": "AGENT_HANDOFF", "detail": handoff[:200], "robot": "pode1"})
    (tmp_path / "fleet_record.jsonl").write_text("\n".join(json.dumps(r) for r in rows))
    (tmp_path / "pick.json").write_text(json.dumps({"short": [], "decisions": {"llm": 1}, "usage": {"calls": 1.0, "fake_calls": 0.0}, **pick}))
    assert check_run.check(tmp_path)[0] == rc


def test_words_in_a_good_answer_are_not_a_refusal(tmp_path):
    row = {"t": 5.0, "out": "EventOut", "level": "INFO", "code": "AGENT_DECISION", "detail": "llm wait {'seconds': 3.0} in 2.10 s, calls 1: authentication_error 401 credit balance", "robot": "pode1"}
    (tmp_path / "fleet_record.jsonl").write_text(json.dumps(row))
    (tmp_path / "pick.json").write_text(json.dumps({"short": [], "decisions": {"llm": 1}, "usage": {"calls": 1.0}}))
    assert check_run.check(tmp_path)[0] == 0


needs_bash = pytest.mark.skipif(os.name == "nt", reason="arm.sh runs in WSL")
OK = (0, "", 0)


def arm(tmp_path, runs, *names, memory=None, block_keep=False):
    """가짜 run.sh · compare.py · 파이썬으로 arm.sh를 돈다. runs: 판 이름 -> (run.sh exit, 무효인 까닭, check_run exit). 돈 판 이름과 exit, 남은 기억을 낸다."""
    top = tmp_path / "top"
    (top / "a/agent_arm").mkdir(parents=True), (top / "2026-12-22/agent_gz").mkdir(parents=True), (tmp_path / "out").mkdir(), (tmp_path / "bin").mkdir(), (tmp_path / "keys").mkdir()
    out, gz = tmp_path / "out", top / "2026-12-22/agent_gz"
    (top / "a/agent_arm/arm.sh").write_bytes((HERE / "arm.sh").read_bytes().replace(b"sleep 20", b"sleep 0"))
    (gz / "cmp_plan.txt").write_text("".join(f"{k}{n} P4 P1\n" for k in "AB" for n in "123"))
    (gz / "run.sh").write_text('echo "$1 $2 $3 $4 $AGENT_ENV_DIR" >> "$GZ_OUT/ran"; mkdir -p "$GZ_OUT/$1"; echo "$1 arm $4 $(sed -n 4p "$GZ_OUT/say_$1") cmp P4+P1 start x" > "$GZ_OUT/$1/meta.txt"; [ "$4" = rule ] || echo "$1" >> "$GZ_OUT/agent_memory.jsonl"; exit $(sed -n 1p "$GZ_OUT/say_$1")\n')
    for name, (rc, why, check, *tools) in runs.items():
        (out / f"say_{name}").write_text(f"{rc}\n{why}\n{check}\n{(tools or ['built b script s pick p'])[0]}\n")
    # python3 하나로 key_check(0) · check_run(셋째 줄) · compare --why(둘째 줄)를 흉내 낸다
    fake = tmp_path / "bin/python3"
    fake.write_text('#!/bin/bash\ncase $1 in *key_check.py) exit 0 ;; *check_run.py) exit $(sed -n 3p "$GZ_OUT/say_$(basename "$2")") ;; *compare.py) sed -n 2p "$GZ_OUT/say_$4" | grep . ; exit 0 ;; esac\n')
    fake.chmod(0o755)
    (tmp_path / "venv/bin").mkdir(parents=True)
    (tmp_path / "venv/bin/python").write_text(fake.read_text()), (tmp_path / "venv/bin/python").chmod(0o755)
    if memory:
        (out / "agent_memory.jsonl").write_text(memory)
    if block_keep:
        (out / "memory_before").write_text("not a folder")
    env = {**os.environ, "PATH": f"{tmp_path / 'bin'}:{os.environ['PATH']}", "GZ_OUT": str(out), "AGENT_ENV_DIR": "keys", "AGENT_VENV": str(tmp_path / "venv")}
    got = subprocess.run(["bash", str(top / "a/agent_arm/arm.sh"), *names], cwd=tmp_path, env=env, capture_output=True, text=True)
    ran = (out / "ran").read_text().split("\n")[:-1] if (out / "ran").exists() else []
    mem = out / "agent_memory.jsonl"
    return got.returncode, ran, mem.read_text().split() if mem.exists() else None


@needs_bash
def test_the_arm_runs_in_order_with_an_absolute_key_folder(tmp_path):
    rc, ran, mem = arm(tmp_path, {"RA1": OK, "GA1": OK, "GB1": OK}, "RA1", "GA1", "GB1")
    want = ("RA1 A 1 rule", "GA1 A 1 agent", "GB1 B 1 agent")
    assert rc == 0 and ran == [f"{n} {tmp_path / 'keys'}" for n in want] and mem == ["GA1", "GB1"]


@needs_bash
def test_the_twelve_runs_take_turns(tmp_path):
    names = [arm_ + cell for n in "123" for k in "AB" for cell in [k + n] for arm_ in "RG"]
    rc, ran, _ = arm(tmp_path, dict.fromkeys(names, OK))
    assert rc == 0 and [r.split()[0] for r in ran] == names


@needs_bash
@pytest.mark.parametrize("name", ["A1", "GC1", "GA4", "GA1b"])
def test_a_wrong_name_starts_nothing(tmp_path, name):
    rc, ran, _ = arm(tmp_path, {}, name)
    assert rc == 2 and ran == []


@needs_bash
def test_an_uncounted_run_leaves_no_memory_and_is_run_again(tmp_path):
    rc, ran, mem = arm(tmp_path, {"GA1": (0, "rtf 0.85", 0), "GA1b": (0, "", 4), "GA1c": OK, "GB1": OK}, "GA1", "GB1")
    assert rc == 0 and [r.split()[0] for r in ran] == ["GA1", "GA1b", "GA1c", "GB1"] and mem == ["GA1c", "GB1"]


@needs_bash
@pytest.mark.parametrize("runs, want, ran_n", [
    ({"GA1": (0, "", 7)}, 7, 1),  # 키 · 크레딧 거절: 거기서 멈춘다
    ({"GA1": (1, "", 0)}, 1, 1),  # run.sh가 실패
    ({"GA1": (3, "", 0)}, 1, 30),  # 다른 Gazebo 때문에 거절: 기다렸다 다시, 끝내 안 되면 멈춘다
    ({"GA1": (0, "rtf 0.85", 0), "GA1b": (0, "rtf 0.81", 0)}, 5, 2),  # 같은 까닭의 무효 두 번(숫자는 지우고 견준다)
    ({"GA1": (0, "rtf 0.85; truth gap 0.41 s", 0), "GA1b": (0, "rtf 0.81", 0)}, 5, 2),  # 까닭이 여럿이면 하나만 겹쳐도 같은 까닭이다
    ({"GA1": (0, "truth gap 0.41 s", 0), "GA1b": (0, "rtf 0.81", 0), "GA1c": (0, "truth gap 0.3 s", 0)}, 5, 3),
    ({"GA1": OK, "GB1": (0, "", 0, "built b2 script s pick p")}, 6, 2),  # 배치 도중에 빌드나 도구가 바뀌었다
    ({"GA1": (0, "", 4), "GA1b": (0, "rtf 0.85", 0), "GA1c": (0, "", 4)}, 5, 3),  # 두 번까지 다시 돌고 멈춘다
])
def test_when_the_arm_stops(tmp_path, runs, want, ran_n):
    rc, ran, mem = arm(tmp_path, runs, "GA1", "GB1")
    assert rc == want and len(ran) == ran_n and mem == (["GA1"] if runs["GA1"] == OK else None)


@needs_bash
def test_the_arm_starts_from_an_empty_memory_and_never_loses_one(tmp_path):
    rc, ran, mem = arm(tmp_path, {"GA1": OK}, "GA1", memory="old\n")
    assert rc == 2 and ran == [] and mem == ["old"]


@needs_bash
def test_no_run_without_a_memory_copy(tmp_path):
    rc, ran, mem = arm(tmp_path, {"GB1": OK}, "GB1", memory="GA1\n", block_keep=True)
    assert rc != 0 and ran == [] and mem == ["GA1"]


def test_a_run_with_another_build_or_tool_is_never_the_same(tmp_path):
    def load(script="s", build="b"):
        (tmp_path / "pick.json").write_text(json.dumps({"bad": [], "notes": [], "faults": [], "short": [], "run_contacts": {}, "run_held": {}, "run_held_before": {}, "decisions": {}, "usage": {}, "truth_gap_s": 0.0, "left_in_place": []}))
        (tmp_path / "verdict.json").write_text(json.dumps({"valid": True, "why": []}))
        (tmp_path / "fleet_record.jsonl").write_text("")
        (tmp_path / "meta.txt").write_text(f"GA1 kind A layout 1 arm agent gui false built {build} script {script} pick p cmp P1+P4 start x\n")
        return compare.load(tmp_path)["same"]
    assert load() == ("b", "s", "p") and len({load(), load("ea58c3ec8d"), load("3368913551"), load(build="b2")}) == 4
    patch = "+sim.patch(877e00a9af)"  # 옛 비교의 예외(README 7.6 · 7.7)는 없앴다
    assert load("3368913551") != load("ea58c3ec8d") and load(build=f"e7adae582{patch}") != load(build=f"24c4a166b{patch}")


def test_a_run_the_api_refused_is_not_compared(tmp_path):
    (tmp_path / "pick.json").write_text(json.dumps({"bad": [], "notes": [], "faults": [], "short": [], "run_contacts": {}, "run_held": {}, "run_held_before": {}, "decisions": {"llm": 1}, "usage": {}, "truth_gap_s": 0.0, "left_in_place": []}))
    (tmp_path / "verdict.json").write_text(json.dumps({"valid": True, "why": []}))
    (tmp_path / "meta.txt").write_text("GA1 kind A layout 1 arm agent gui false built b script s pick p cmp P4+P1 start x\n")
    assert compare.load(tmp_path)["bad"] == ["no fleet_record.jsonl"]
    row = {"t": 9.0, "out": "EventOut", "level": "WARN", "code": "AGENT_HANDOFF", "detail": KEY, "robot": "pode1"}
    (tmp_path / "fleet_record.jsonl").write_text(json.dumps(row))
    assert len(compare.load(tmp_path)["bad"]) == 1 and "API refused" in compare.load(tmp_path)["bad"][0]


@needs_bash
def test_a_fault_put_in_after_the_orders_gets_its_full_time(tmp_path):
    text = (GZ / "run.sh").read_text(encoding="utf-8")
    line = next(x.strip() for x in text.splitlines() if "open_at" in x)
    code = f'more=3; fault_open() {{ [ "$1" = x ] || [ -n "$open" ]; }}; CMP=P4; done_at=100; now=$1; open=$2; open_at=$3\n{line}\necho "$more $open_at"'

    def say(*a):
        return subprocess.run(["bash", "-c", code, "-", *a], capture_output=True, text=True).stdout.split()
    assert say("100", "1", "") == ["200", "100"] and say("150", "1", "100") == ["200", "100"]
    assert say("150", "1", "") == ["250", "150"]  # 50초 뒤에 들어갔다: 그때부터 200 s
    assert say("180", "", "150") == ["3"]


def test_run_sh_takes_the_key_folder_from_the_environment():
    text = (GZ / "run.sh").read_text(encoding="utf-8")
    assert "agent) export AGENT_RECOVERY=1 AGENT_ENV_DIR=${AGENT_ENV_DIR:-$TOP} ;;" in text
    assert 'agent_ready "${AGENT_ENV_DIR:-$TOP}"' in text and 'agent_env_dir: \\"$AGENT_ENV_DIR\\"' in text
    assert not re.search(r"ANTHROPIC_API_KEY=", text)


@needs_bash
@pytest.mark.parametrize("whats, open_", [([], False), (["armed"], False), (["armed", "injected"], True), (["armed", "injected", "stuck", "solved"], True),
                                          (["injected", "solved", "cleared"], False), (["injected", "cleared", "armed"], False), (["injected", "cleared", "injected"], True),
                                          (["armed", "not_injected", "cleared"], False)])
def test_the_run_waits_only_for_a_fault_that_was_put_in(tmp_path, whats, open_):
    (tmp_path / "faults.jsonl").write_text("".join(json.dumps({"t": 1.0, "what": w, "fault": "P4-1"}) + "\n" for w in whats))
    line = next(x for x in (GZ / "run.sh").read_text(encoding="utf-8").splitlines() if x.startswith("fault_open()"))
    assert (subprocess.run(["bash", "-c", line + "; fault_open"], cwd=tmp_path).returncode == 0) is open_


@needs_bash
@pytest.mark.parametrize("ended", [False, True])
def test_what_a_dead_shell_left_running_is_stopped(tmp_path, ended):
    def left(name):
        return subprocess.Popen(["bash", "-c", f"trap '' INT; exec -a {name} sleep 60"], start_new_session=True)
    mine, other = left("agent_gz/gz"), left("someone_else")
    (tmp_path / "RA1").mkdir()
    (tmp_path / "RA1/meta.txt").write_text("RA1 kind A\n" + ("end: finished\n" if ended else ""))
    (tmp_path / "RA1/pids.txt").write_text(f"launch 999999 bag {mine.pid} gate {other.pid}\nmonitor  inject  vision\n")
    shell = subprocess.Popen(["sleep", "1"])
    guard = subprocess.Popen(["bash", str(HERE / "guard.sh"), str(shell.pid)], env={**os.environ, "GZ_OUT": str(tmp_path)})
    try:
        assert mine.poll() is None  # 셸이 살아 있는 동안에는 건드리지 않는다
        shell.wait(5)
        if not ended:
            mine.wait(10)
        guard.wait(15)
        assert (mine.poll() is None) is ended and other.poll() is None  # 남의 프로그램은 PID가 적혀 있어도 멈추지 않는다
    finally:
        for p in (mine, other):
            p.kill()
