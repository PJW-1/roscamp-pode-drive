"""비용 상한과 판정 셈의 시험(ROS · 네트워크 없음): python -m pytest results/2026-12-23/agent_gz_now/test_now.py"""
import json
import subprocess
import sys
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import budget  # noqa: E402
import side_by_side as sbs  # noqa: E402

RULE = {"solved": 8, "counted": 24, "contacts": 10, "isolated": 16, "lost_drives": 1, "held_new": 0}
AGENT = {"solved": 22, "counted": 24, "contacts": 9, "isolated": 4, "lost_drives": 8, "held_new": 0}
BACK = {"solved": 23, "counted": 24, "contacts": 8, "isolated": 2, "lost_drives": 4, "held_new": 0}


def usage(folder, *details, ended=True):
    folder.mkdir()
    (folder / "meta.txt").write_text("start\n" + "end: finished\n" * ended, encoding="utf-8")
    if ended:
        (folder / "pick_judge.txt").write_text("", encoding="utf-8")
    lines = [json.dumps({"t": 1.0, "out": "EventOut", "code": "AGENT_USAGE", "detail": d, "robot": "pode1"}) + "\n" for d in details]
    (folder / "fleet_record.jsonl").write_text("".join(lines) + '{"t": 2.0, "code": "AGENT_USAGE", "deta', encoding="utf-8")


def test_the_money_of_every_run_counts_and_a_missed_answer_is_not_free(tmp_path):
    usage(tmp_path / "GA1", "calls=2 cost_usd=0.040000 errors=0 timeouts=0", "calls=8 cost_usd=0.135528 decisions={'llm': 8} errors=0 timeouts=1")
    usage(tmp_path / "GA1b", "calls=1 cost_usd=0.020000 errors=1 timeouts=0")
    assert budget.spent(tmp_path) == pytest.approx(0.135528 + 0.05 + 0.02 + 0.05)
    usage(tmp_path / "GB1", "calls=1 cost_usd=0.020000 errors=0 timeouts=0", ended=False)  # 도는 중이거나 끊긴 판: 적기 전의 물음 둘
    assert budget.spent(tmp_path) == pytest.approx(0.255528 + 0.02 + 0.10)
    assert budget.spent(tmp_path / "none") == 0.0


def test_the_cap_follows_the_money_left_and_stops_before_it_is_gone(tmp_path):
    assert [budget.cap_for(x) for x in (1.0, 0.70, 0.35, 0.18, 0.14, -0.2)] == [20, 20, 10, 5, 0, 0]
    params = tmp_path / "p.yaml"
    params.write_text("agent_timeout_s: 7.0\nagent_call_cap: 20             # note\n", encoding="utf-8")
    runs = tmp_path / "runs"
    runs.mkdir()
    usage(runs / "GA1", "calls=20 cost_usd=0.660000 errors=0 timeouts=0")

    def ask():
        return subprocess.run([sys.executable, str(HERE / "budget.py"), str(runs), str(params), "1.0"], check=False).returncode
    assert ask() == 0 and params.read_text(encoding="utf-8") == "agent_timeout_s: 7.0\nagent_call_cap: 9             # note\n"
    usage(runs / "GB1", "calls=9 cost_usd=0.250000 errors=0 timeouts=0")
    assert ask() == 8 and "agent_call_cap: 0 " in params.read_text(encoding="utf-8")  # 다시 도는 판도 묻지 못한다
    usage(runs / "GB1b", "calls=0 cost_usd=0.000000 errors=0 timeouts=0", ended=False)
    assert ask() == 9
    time.sleep(0.05)
    usage(runs / "GA2", "calls=0 cost_usd=0.000000 errors=0 timeouts=0")  # 주문이 끝나 치우는 중인 판은, 앞에 끊긴 판이 있어도 멈추지 않는다
    assert ask() == 8


def says(key, value, other):
    return sbs.against({**AGENT, key: value}, other)[key]["is"]


def test_the_table_of_the_readme():
    assert [says("solved", n, RULE) for n in (18, 19)] == ["same", "better"]
    assert [says("contacts", n, RULE) for n in (21, 22)] == ["same", "worse"]
    assert [says("lost_drives", n, AGENT) for n in (0, 1, 2)] == ["better", "better", "same"]
    for key, before, back in (("solved", (10, 11), (11, 12)), ("contacts", (20, 19), (19, 18)), ("isolated", (13, 12), (9, 8)), ("lost_drives", (19, 18), (13, 12))):
        for (worse, same), other in ((before, AGENT), (back, BACK)):
            assert (says(key, worse, other), says(key, same, other)) == ("worse", "same"), (key, worse, same)
    assert says("solved", 24, AGENT) == says("solved", 24, BACK) == "same"


def test_a_pass_needs_all_three():
    good = {**AGENT, "solved": 19, "contacts": 21}
    assert all(sbs.verdict(good, RULE).values())
    for bad in ({"solved": 18}, {"contacts": 22}, {"held_new": 1}):
        assert not all(sbs.verdict({**good, **bad}, RULE).values())


def test_stopping_ends_arm_before_the_run_and_lets_the_run_clean_up(tmp_path):
    """가짜 arm.sh · run.sh로: 다 쓰면 run.sh의 trap이 돌고 arm.sh는 다음 판을 시작하지 않는다."""
    if sys.platform == "win32":
        pytest.skip("needs pgrep")
    for name, text in {
        "agent_arm/turns.sh": 'bash "$(dirname "$0")/arm.sh" "$@"; rc=$?; echo turns >> "$GZ_OUT/log"; exit $rc\n',
        "agent_arm/arm.sh": 'for i in 1 2; do bash "$(dirname "$0")/../agent_gz/run.sh" "$1$i"; done\n',
        "agent_gz/run.sh": 'mkdir -p "$GZ_OUT/$1"; echo start > "$GZ_OUT/$1/meta.txt"\ntrap \'sleep 2; echo cleaned >> "$GZ_OUT/log"; exit 130\' TERM\n'
                           'echo "$1" >> "$GZ_OUT/log"; printf \'%s\\n\' \'{"code": "AGENT_USAGE", "detail": "calls=9 cost_usd=0.950000 errors=0 timeouts=0"}\' > "$GZ_OUT/$1/fleet_record.jsonl"\n'
                           "for k in $(seq 60); do sleep 1; done\n"}.items():
        (tmp_path / name).parent.mkdir(exist_ok=True)
        (tmp_path / name).write_text(text, encoding="utf-8")
    here = tmp_path / "agent_gz_now"
    here.mkdir()
    for name in ("run6.sh", "budget.py"):
        (here / name).write_text((HERE / name).read_text(encoding="utf-8"), encoding="utf-8")
    data = tmp_path / "src/pc/fleet_core/fleet_core/data"
    data.mkdir(parents=True)
    (data / "fleet_params.yaml").write_text('agent_call_cap: 20 # x\nagent_rl_policy: ""\n', encoding="utf-8")
    env = {"PATH": "/usr/bin:/bin", "HOME": str(tmp_path), "GZ_OUT": str(tmp_path / "out"), "SRC": str(tmp_path / "src")}
    got = subprocess.run(["bash", str(here / "run6.sh"), "GA1", "GB1"], env=env, capture_output=True, text=True, timeout=40, check=False)
    assert got.returncode != 0 and "stopped at GA1" in got.stdout
    assert (tmp_path / "out/log").read_text().split() == ["GA11", "cleaned", "turns"]  # 다 치운 뒤에야 turns.sh가 끝난다
