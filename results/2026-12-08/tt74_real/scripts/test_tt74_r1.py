"""tt74_r1.sh 시험: DRY=1(명령 순서)과 가짜 ssh · ros2로 끝까지 돌리기. 로봇 · ROS에 닿지 않는다(리눅스 bash 필요).
  python3 -m pytest -q results/2026-12-08/tt74_real/scripts/test_tt74_r1.py
가짜 실행은 스크립트를 tmp 아래 같은 깊이(results/x/y/scripts)에 복사해 돌린다: 판 기록이 저장소에 생기지 않고,
pc_env.sh도 가짜를 읽는다.
"""
import csv
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / "tt74_r1.sh"
G, RPP = "FollowPathMPPI_G", "FollowPathGoal"


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


def test_script_parses():
    assert subprocess.run(["bash", "-n", str(SCRIPT)]).returncode == 0
    assert subprocess.run(["bash", "-n", str(HERE / "tt74_order.sh")]).returncode == 0


@pytest.mark.parametrize("stack, pairs, regen, want", [("A1", "RCRCRC", "0", "False"), ("B1", "CRCRCR", "1", "True"),
                                                        ("B2", "RCRCRC", "1", "True"), ("A2", "CRCRCR", "0", "False")])
def test_dry_run_order_for_each_stack(stack, pairs, regen, want):
    run, lines = _dry(STACK=stack)
    assert run.returncode == 0, run.stdout + run.stderr
    assert any(f"MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN={regen} ./start.sh pode2 0.12 0.10 1.5708 0.12" in ln
               for ln in lines)
    legs = [re.match(r"구간 (\d+) 짝 (\S+) (\S+) (\S+) -> ", ln) for ln in lines]
    legs = [m.groups() for m in legs if m]
    assert legs[0][2:] == (RPP, "start")
    got = "".join("C" if legs[i][2] == G else "R" for i in range(1, 13, 2))
    assert got == pairs and len(legs) == 13
    assert [x[3] for x in legs[1:]] == ["to_e3", "to_oout"] * 6
    checks = [ln for ln in lines if ln.startswith("[pc] ros2 param get /pode2/controller_server FollowPath")]
    assert checks == ["[pc] ros2 param get /pode2/controller_server FollowPathMPPI_G.delay_comp_settle_enabled (기대 True)",
                      f"[pc] ros2 param get /pode2/controller_server FollowPathMPPI_G.regenerate_noises (기대 {want})",
                      f"[pc] ros2 param get /pode2/controller_server FollowPathMPPI.regenerate_noises (기대 {want})"]
    assert sum("짝" in ln and "메모" in ln for ln in lines) == 6
    assert any(f"bag_record.sh start pode2 1208_{stack}" in ln for ln in lines)


def test_dry_run_order_check_tape_pause_stop_fetch():
    _, lines = _dry(STACK="A1")

    def at(text):
        found = [i for i, ln in enumerate(lines) if text in ln]
        assert found, text
        return found[0]
    start = at("./start.sh")
    param = at("delay_comp_settle_enabled")
    first = at("ros2 action send_goal")
    tape = at("줄자: O_OUT")
    pause = at("{command: 1}")
    stop = at("./stop.sh")
    fetch = at("scp -q -r pinky@192.168.0.201:nav2fleet_real/bags/1208_A1")
    assert at("bag_record.sh start pode2 1208_A1") < start < param < first < tape < pause < stop < fetch
    assert "timeout -k 5 30 ros2 service call /pode2/lifecycle_manager_navigation/manage_nodes" in lines[pause]
    pubs = [ln for ln in lines if "/pode2/controller_selector" in ln]
    assert len(pubs) == 1 + 6 + 1 and "{data: FollowPathGoal}" in pubs[-1]


@pytest.mark.parametrize("extra", [{}, {"STACK": "C1"}, {"STACK": "A1", "SSH_MUX": "2"},
                                   {"STACK": "A1", "OVER_SLOW_STOP": "x"}, {"STACK": "A1", "TAG": "a b"}])
def test_bad_values_are_refused(extra):
    run, _ = _dry(**extra)
    assert run.returncode == 2 and "[robot]" not in run.stdout


# ---- 가짜 ssh · ros2로 끝까지 ----
FAKE_SSH = r"""#!/bin/bash
for a in "$@"; do [ "$a" = -O ] && exit 0; done
cmd=${@: -1}
echo "$cmd" >> "$FAKE/ssh.log"
case $cmd in
  *"ros2 action send_goal"*)
    sleep "${FAKE_GOAL_S:-0.2}"; echo "Goal finished with status: ${FAKE_STATUS:-SUCCEEDED}"; exit "${FAKE_GOAL_RC:-0}" ;;
  *"vcgencmd get_throttled; vcgencmd measure_temp"*) echo "throttled=0x0"; echo "temp=50.0'C" ;;
  *"vcgencmd get_throttled"*)
    n=$(( $(cat "$FAKE/th_n" 2>/dev/null || echo 0) + 1 )); echo $n > "$FAKE/th_n"
    if [ $n -gt "${FAKE_THROTTLE_AFTER:-0}" ]; then echo "throttled=${FAKE_THROTTLE:-0x0}"; else echo "throttled=0x0"; fi ;;
  *"vcgencmd measure_temp"*) echo "temp=50.0'C" ;;
  *"over_slow"*) echo "${FAKE_OVER:-0}" ;;
  *SOURCE_COMMIT*) echo abc1234 ;;
  *"logs/launch.pid"*) exit 1 ;;
  *"Failed to load"*) exit 1 ;;
  *"MPPI G regen on"*) exit "${FAKE_REGEN_LINE:-1}" ;;
  *"ls -t logs/launch_"*) echo logs/launch_1.log ;;
  *"cpu_log.py --help"*) echo "--all --split" ;;
esac
exit 0
"""
FAKE_ROS2 = r"""#!/bin/bash
echo "ros2 $*" >> "$FAKE/ros2.log"
case "$1 $2" in
  "topic pub")
    for a in "$@"; do case $a in "{data: "*) sel=${a#\{data: }; echo "${sel%\}}" > "$FAKE/sel" ;; esac; done ;;
  "topic echo")
    topic=$3; [ "$3" = --once ] && topic=$4
    case $topic in
      */state) echo IDLE ;;
      */battery/percent)
        if [ -s "$FAKE/batt" ]; then head -1 "$FAKE/batt"; [ "$(wc -l < "$FAKE/batt")" -gt 1 ] && sed -i 1d "$FAKE/batt"
        else echo "${FAKE_BATT:-80.0}"; fi ;;
      */amcl_pose) printf 'x: 0.19\ny: 0.61\nz: 0.0\n---\n' ;;
      */compute_ms)
        ctl=$(sed -n 's|^/[a-z0-9_]*/\(.*\)/compute_ms$|\1|p' <<<"$topic")
        if [ "$ctl" = "$(cat "$FAKE/sel" 2>/dev/null)" ] && [ -z "${FAKE_NO_G:-}" ]; then echo "data: 9.0"; exit 0; fi
        trap 'exit 130' INT; while true; do sleep 0.05; done ;;
    esac ;;
  "param get")
    case $4 in
      controller_plugins) echo "String values are: ['FollowPath', 'FollowPathGoal', 'FollowPathMPPI', 'FollowPathMPPI_G']" ;;
      default_nav_to_pose_bt_xml) echo "String value is: /x/bt/navigate_to_pose_goal_keep.xml" ;;
      *delay_comp_settle_enabled) echo "Boolean value is: True" ;;
      *regenerate_noises) echo "Boolean value is: ${FAKE_REGEN:-False}" ;;
    esac ;;
  "service call") echo "response: ok" ;;
esac
exit 0
"""


def _fake_run(tmp_path, stack, answers, batt=None, **extra):
    repo = tmp_path / "repo"
    if batt:
        (tmp_path / "batt").write_text("".join(f"{b}\n" for b in batt))
    sdir = repo / "results" / "x" / "tt74_real" / "scripts"
    sdir.mkdir(parents=True)
    shutil.copy(SCRIPT, sdir)
    (repo / "tools" / "real_pode").mkdir(parents=True)
    (repo / "tools" / "real_pode" / "pc_env.sh").write_text("return 0\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "ssh").write_text(FAKE_SSH)
    (fake / "ros2").write_text(FAKE_ROS2)
    (fake / "ss").write_text("#!/bin/bash\necho 'UNCONN 0 0 0.0.0.0:11811 0.0.0.0:*'\n")
    (fake / "ping").write_text('#!/bin/bash\necho "ping $*" >> "$FAKE/ping.log"\nexit "${FAKE_PING_RC:-0}"\n')
    (fake / "scp").write_text(f'#!/bin/bash\necho "scp $*" >> "{tmp_path}/scp.log"\nexit 0\n')
    for f in fake.iterdir():
        f.chmod(0o755)
    inp = tmp_path / "input.txt"
    inp.write_text("".join(a + "\n" for a in answers))
    env = {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path), "FAKE": str(tmp_path), "STACK": stack,
           "RVIZ": "0", "TT74_INPUT": str(inp), "XDG_RUNTIME_DIR": str(tmp_path), **extra}
    run = subprocess.run(["bash", str(sdir / "tt74_r1.sh")], env=env, capture_output=True, text=True, timeout=300)
    runs = repo / "results" / "x" / "tt74_real" / "runs"
    return run, runs


def _rows(path):
    return list(csv.DictReader(path.open(encoding="utf-8")))


def test_fake_run_a1_with_a_d4_pair_redo_and_tape_ok(tmp_path):
    answers = ["", "D4 사람이 길에 들어옴", "", "", "", "", "", "", "1.0 -1.0"]
    run, runs = _fake_run(tmp_path, "A1", answers)
    assert run.returncode == 0, run.stdout + run.stderr
    legs = _rows(runs / "legs_1208_A1.csv")
    assert len(legs) == 1 + 12 + 2
    assert [x["controller"] for x in legs[1:13:2]] == [RPP, G, RPP, G, RPP, G]
    assert [x["redo_of"] for x in legs[13:]] == ["2", "2"] and {x["controller"] for x in legs[13:]} == {G}
    assert all(x["status"] == "SUCCEEDED" and x["watch"] == "ok" for x in legs)
    notes = _rows(runs / "notes_1208_A1.csv")
    assert [(n["pair"], n["legs"], n["code"]) for n in notes] == [("2", "3;4", "D4")]
    log = (runs / "run_1208_A1.log").read_text(encoding="utf-8")
    assert "2.2절 파라미터 확인: 정착 True, regen False" in log
    assert "다시 돌기에 올림: 짝 2" in log
    assert re.search(r"줄자 0\.010 -0\.010 m, amcl-십자 0\.010 -0\.010 m, 차이 0\.000 0\.000 m \(0\.05 m 안\)", log)
    ros = (tmp_path / "ros2.log").read_text()
    # 줄자 확인(amcl_pose) 뒤에 PAUSE
    assert ros.index("amcl_pose") < ros.index("{command: 1}")
    assert "MPPI_G=1 MPPI_G_SETTLE=1 MPPI_G_REGEN=0 ./start.sh" in (tmp_path / "ssh.log").read_text()


def test_fake_run_b_stack_needs_the_regen_line_and_true_params(tmp_path):
    answers = [""] * 6 + ["0 0"]
    run, runs = _fake_run(tmp_path, "B1", answers, FAKE_REGEN="True", FAKE_REGEN_LINE="0")
    assert run.returncode == 0, run.stdout + run.stderr
    log = (runs / "run_1208_B1.log").read_text(encoding="utf-8")
    assert "regen True" in log and "(0.05 m 안)" in log
    legs = _rows(runs / "legs_1208_B1.csv")
    assert [x["controller"] for x in legs[1:13:2]] == [G, RPP, G, RPP, G, RPP]


def test_fake_run_refuses_a_stack_whose_params_differ(tmp_path):
    run, runs = _fake_run(tmp_path, "A2", [], FAKE_REGEN="True")
    assert run.returncode == 1
    log = (runs / "run_1208_A2.log").read_text(encoding="utf-8")
    assert "2.2절 파라미터가 다르다: FollowPathMPPI_G.regenerate_noises 기대 False" in log
    assert "send_goal" not in (tmp_path / "ssh.log").read_text()
    assert "{command: 1}" in (tmp_path / "ros2.log").read_text()  # 내릴 때는 PAUSE


def test_fake_run_regen_off_stack_refuses_a_regen_line(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [], FAKE_REGEN_LINE="0")
    assert run.returncode == 1
    assert "regen 끔 스택인데" in (runs / "run_1208_A1.log").read_text(encoding="utf-8")


def test_fake_run_stops_on_over_slow(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [], FAKE_OVER="1")
    assert run.returncode == 1
    log = (runs / "run_1208_A1.log").read_text(encoding="utf-8")
    assert "멈춤: MPPI 호출이 50 ms를 넘었다" in log
    assert len(_rows(runs / "legs_1208_A1.csv")) == 1  # 출발 구간만


def test_fake_run_stops_on_throttle(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [], FAKE_THROTTLE="0x4")
    assert run.returncode == 1 and "쓰로틀 비트" in (runs / "run_1208_A1.log").read_text(encoding="utf-8")


def test_fake_run_refuses_low_battery_at_start(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [], FAKE_BATT="45.0")
    assert run.returncode == 1 and "50 % 미만" in (runs / "run_1208_A1.log").read_text(encoding="utf-8")
    assert "send_goal" not in (tmp_path / "ssh.log").read_text()


def test_fake_run_marks_d2_when_tape_and_amcl_differ(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [""] * 6 + ["8 0"])
    assert run.returncode == 0, run.stdout + run.stderr
    assert "D2: 0.05 m 넘음" in (runs / "run_1208_A1.log").read_text(encoding="utf-8")


def test_fake_run_selection_mismatch_is_d5_and_redone_at_most_twice(tmp_path):
    # G의 compute_ms가 오지 않는다: 후보 짝 셋 모두 D5, 다시 돌기는 2짝까지
    run, runs = _fake_run(tmp_path, "A1", [""] * 8 + ["0 0"], FAKE_NO_G="1")
    assert run.returncode == 0, run.stdout + run.stderr
    legs = _rows(runs / "legs_1208_A1.csv")
    assert len(legs) == 1 + 12 + 4
    assert [x["redo_of"] for x in legs[13:]] == ["2", "2", "4", "4"]
    log = (runs / "run_1208_A1.log").read_text(encoding="utf-8")
    assert log.count("D5: 짝") == 3 + 2 and "다시 돌기 2짝을 다 썼다" in log


def test_fake_run_failed_leg_stops_the_stack(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [], FAKE_STATUS="ABORTED")
    assert run.returncode == 1
    assert "S1 실패로 센다" in (runs / "run_1208_A1.log").read_text(encoding="utf-8")


# ---- 12-05 Codex 1회차: 로봇 쪽 goal 시간 제한 · 연결 감시 · 짝 뒤 배터리 · D6 메모 ----
def test_dry_goal_runs_on_the_robot_under_a_robot_side_time_limit():
    _, lines = _dry(STACK="A1")
    goals = [ln for ln in lines if "ros2 action send_goal" in ln]
    assert len(goals) == 13 and all(ln.startswith("[robot] ") for ln in goals)
    g = goals[1]
    assert "setsid -w env --default-signal=INT timeout -s INT -k 10 120 ros2 action send_goal /pode2/navigate_to_pose" in g
    assert "> logs/goal_1208_A1_1.log 2>&1 < /dev/null" in g and "SUPER=1 source env.sh" in g
    assert sum("1 s마다 ping 192.168.0.201" in ln for ln in lines) == 13


def test_fake_goal_is_sent_from_the_robot_and_the_link_is_pinged(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [""] * 6 + ["0 0"], FAKE_GOAL_S="1.5")
    assert run.returncode == 0, run.stdout + run.stderr
    ssh = (tmp_path / "ssh.log").read_text()
    assert ssh.count("timeout -s INT -k 10 120 ros2 action send_goal") == 13
    assert "ping -c 1 -W 1 192.168.0.201" in (tmp_path / "ping.log").read_text()


@pytest.mark.parametrize("extra", [{"FAKE_PING_RC": "1", "FAKE_GOAL_S": "8"}, {"FAKE_GOAL_RC": "255"}])
def test_fake_lost_link_during_a_goal_says_stop_the_wheels_and_stops_the_stack(tmp_path, extra):
    run, runs = _fake_run(tmp_path, "A1", [], **extra)
    assert run.returncode == 1
    log = (runs / "run_1208_A1.log").read_text(encoding="utf-8")
    assert "바퀴를 손으로 멈춰라(1.5절)" in log
    # 끝을 모르는 구간은 link_lost 표시로 남긴다(2회차)
    assert [x["status"] for x in _rows(runs / "legs_1208_A1.csv")] == ["LINK_LOST"]


def test_fake_battery_low_after_a_middle_pair_stops_before_the_next(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [], batt=["80", "80", "80", "35"])
    assert run.returncode == 1
    assert len(_rows(runs / "legs_1208_A1.csv")) == 1 + 6
    assert "D3" in (runs / "run_1208_A1.log").read_text(encoding="utf-8")


def test_fake_battery_low_after_the_last_pair_stops_before_the_redo_pairs(tmp_path):
    answers = ["", "D4 사람"] + [""] * 4
    run, runs = _fake_run(tmp_path, "A1", answers, batt=["80"] * 6 + ["35"])
    assert run.returncode == 1
    assert len(_rows(runs / "legs_1208_A1.csv")) == 1 + 12
    assert "D3" in (runs / "run_1208_A1.log").read_text(encoding="utf-8")


def test_fake_battery_low_after_the_very_last_pair_is_recorded_and_the_tape_is_still_checked(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [""] * 6 + ["0 0"], batt=["80"] * 6 + ["35"])
    assert run.returncode == 0, run.stdout + run.stderr
    log = (runs / "run_1208_A1.log").read_text(encoding="utf-8")
    assert "D3" in log and "(0.05 m 안)" in log


def test_fake_throttle_writes_a_d6_note_for_the_batch_it_was_seen_after(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [""] * 3, FAKE_THROTTLE="0x4", FAKE_THROTTLE_AFTER="3")
    assert run.returncode == 1
    notes = _rows(runs / "notes_1208_A1.csv")
    assert [(n["pair"], n["legs"], n["code"]) for n in notes] == [("3", "5;6", "D6")]


# ---- 12-05 Codex 2회차: 마지막 짝 뒤 쓰로틀, 끊긴 구간의 행, 로봇 쪽 시간 제한을 실제로 돌려 봄 ----
def test_fake_throttle_after_the_last_pair_is_a_d6_note_too(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [""] * 6, FAKE_THROTTLE="0x4", FAKE_THROTTLE_AFTER="6")
    assert run.returncode == 1
    notes = _rows(runs / "notes_1208_A1.csv")
    assert [(n["pair"], n["legs"], n["code"]) for n in notes] == [("6", "11;12", "D6")]


def test_fake_throttle_after_the_last_redo_pair_is_a_d6_note_too(tmp_path):
    answers = ["", "D4 사람"] + [""] * 5
    run, runs = _fake_run(tmp_path, "A1", answers, FAKE_THROTTLE="0x4", FAKE_THROTTLE_AFTER="7")
    assert run.returncode == 1
    notes = _rows(runs / "notes_1208_A1.csv")
    assert [(n["pair"], n["legs"], n["code"]) for n in notes][-1] == ("r1", "13;14", "D6")


def test_fake_lost_link_writes_a_link_lost_row_for_that_leg(tmp_path):
    run, runs = _fake_run(tmp_path, "A1", [], FAKE_PING_RC="1", FAKE_GOAL_S="8")
    assert run.returncode == 1
    legs = _rows(runs / "legs_1208_A1.csv")
    assert [(x["idx"], x["status"], x["watch"]) for x in legs] == [("0", "LINK_LOST", "link_lost")]


def _robot_goal_prefix():
    _, lines = _dry(STACK="A1")
    g = next(ln for ln in lines if "ros2 action send_goal" in ln)
    m = re.search(r"(setsid -w env --default-signal=INT timeout -s INT -k 10 )120 ros2 action send_goal", g)
    assert m, g
    return m.group(1)


FAKE_CLI = r"""#!/bin/bash
# 가짜 ros2: SIGINT를 받으면 canceled를 적고 끝난다(ros2 action send_goal의 취소 처리 흉내)
trap 'echo canceled > "$OUT"; exit 130' INT
echo started > "$OUT"
while true; do sleep 0.1; done
"""


def test_the_robot_side_time_limit_sends_sigint_even_when_the_parent_shell_dies(tmp_path):
    import signal
    import time
    cli = tmp_path / "ros2"
    cli.write_text(FAKE_CLI)
    cli.chmod(0o755)
    out = tmp_path / "out.txt"
    cmd = f"{_robot_goal_prefix()}2 {cli} > {tmp_path}/goal.log 2>&1 < /dev/null; echo parent-done"
    p = subprocess.Popen(["bash", "-c", cmd], env={"PATH": "/usr/bin:/bin", "OUT": str(out)},
                         start_new_session=True)
    time.sleep(0.7)
    assert out.read_text().strip() == "started"
    os.killpg(p.pid, signal.SIGHUP)  # ssh가 끊길 때처럼 부모 세션에 HUP
    os.killpg(p.pid, signal.SIGKILL)
    p.wait()
    for _ in range(50):
        if out.read_text().strip() == "canceled":
            break
        time.sleep(0.1)
    assert out.read_text().strip() == "canceled"
