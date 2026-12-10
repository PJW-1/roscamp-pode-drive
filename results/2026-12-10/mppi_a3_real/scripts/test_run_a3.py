"""run_a3.sh 미리 돌리기(DRY=1) 시험. 로봇 · ROS 없이 명령 순서만 본다.
  python3 -m pytest -q results/2026-12-10/mppi_a3_real/scripts/test_run_a3.py
"""
import os
import re
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / "run_a3.sh"
A3 = "FollowPathMPPI_G_settle_A3"
RPP = "FollowPathGoal"
LEG = re.compile(r"구간 (\d+) 묶음 (\d+) (\S+) (\S+) (\S+) -> (\S+) ")


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


def _legs(lines):
    return [m.groups() for m in map(LEG.match, lines) if m]


def test_script_parses():
    assert subprocess.run(["bash", "-n", str(SCRIPT)]).returncode == 0


def test_dry_run_touches_nothing_and_exits_zero():
    before = sorted(p.name for p in HERE.parent.rglob("*"))
    run, lines = _dry()
    assert run.returncode == 0, run.stdout + run.stderr
    assert sorted(p.name for p in HERE.parent.rglob("*")) == before  # runs/ · robot/를 만들지 않는다
    assert not [ln for ln in lines if ln.startswith(("ssh ", "scp "))]


def test_temperature_check_comes_first():
    _, lines = _dry()
    cmds = [ln for ln in lines if ln.startswith(("[robot] ", "[pc] "))]
    assert cmds[0] == "[robot] vcgencmd measure_temp"


def test_blocks_are_abba():
    _, lines = _dry()
    legs = _legs(lines)
    assert legs[0][2:] == (RPP, "start", "P-1", "O_OUT")
    blocks = [legs[1 + 4 * i][2] for i in range(6)]
    assert blocks == [A3, RPP, RPP, A3, A3, RPP]


def test_each_block_selects_and_drives_in_order():
    _, lines = _dry()
    marks = [ln for ln in lines if ln.startswith("고름: ") or LEG.match(ln)]
    assert marks[0] == f"고름: {RPP}" and LEG.match(marks[1])
    body = marks[2:]
    assert len(body) == 6 * 7
    for b in range(6):
        sel1, l1, l2, sel2, l3, sel3, l4 = body[7 * b: 7 * b + 7]
        c = sel1.split(": ")[1]
        assert sel2 == f"고름: {RPP}" and sel3 == f"고름: {c}"
        got = [LEG.match(x).groups()[1:] for x in (l1, l2, l3, l4)]
        assert got == [(str(b + 1), c, "trip", "O_OUT", "E-3"), (str(b + 1), c, "cart", "E-3", "Q2"),
                       (str(b + 1), RPP, "return", "Q2", "E-3"), (str(b + 1), c, "trip", "E-3", "O_OUT")]
    pubs = [ln for ln in lines if "/pode2/controller_selector" in ln]
    assert len(pubs) == 1 + 18 + 1 and "{data: FollowPathGoal}" in pubs[-1]


def test_counted_legs_per_controller_and_returns_are_rpp():
    _, lines = _dry()
    legs = _legs(lines)[1:]
    for c in (A3, RPP):
        assert sum(1 for g in legs if g[2] == c and g[3] == "trip") == 6
        assert sum(1 for g in legs if g[2] == c and g[3] == "cart") == 3
    rets = [g for g in legs if g[3] == "return"]
    assert len(rets) == 6 and all(g[2] == RPP for g in rets)
    assert sum("ros2 action send_goal /pode2/navigate_to_pose" in ln for ln in lines) == 25


def test_goal_poses():
    _, lines = _dry()
    sends = [ln for ln in lines if "send_goal" in ln]
    # E-3 90°, Q2 0°
    assert "position: {x: 0.64, y: 0.24}, orientation: {z: 0.707107, w: 0.707107}" in sends[1]
    assert "position: {x: 1.66, y: 0.15}, orientation: {z: 0.0, w: 1.0}" in sends[2]
    assert "position: {x: 0.18, y: 0.62}" in sends[0]


def test_order_temp_bag_cpu_start_drive_cleanup():
    _, lines = _dry()

    def at(text):
        found = [i for i, ln in enumerate(lines) if text in " ".join(ln.split())]
        assert found, text
        return found[0]

    temp = at("vcgencmd measure_temp")
    bag = at("[robot] BAG_MPPI_A3=1 BAG_IMU=1 ./bag_record.sh start pode2 1210_a3")
    cpu = at("cpu_log.py --out logs/cpu_1210_a3.csv --interval 1 --match component_container --match pode_fsm")
    start = at("[robot] MPPI_A3=1 ./start.sh pode2 0.12 0.10 1.5708 0.12")
    tree = at("default_nav_to_pose_bt_xml (nav2_tree_mppi_a3_")
    first = at("ros2 action send_goal")
    back = max(i for i, ln in enumerate(lines) if "{data: FollowPathGoal}" in ln)
    pause = at("{command: 1}")
    stop = at("[robot] ./stop.sh")
    cpu_stop = at("logs/cpu_1210_a3.pid ] || exit 0")
    bag_stop = at("[robot] ./bag_record.sh stop")
    fetch = at("nav2fleet_real/bags/1210_a3")
    logs = at("nav2fleet_real/logs/cpu_1210_a3.*")
    launch = at("nav2fleet_real/logs/launch_")
    assert temp < bag < cpu < start < tree < first < back < pause < stop < cpu_stop < bag_stop < fetch <= logs < launch


def test_blocks_option_shortens_and_tag_is_used():
    _, lines = _dry(BLOCKS="2", TAG="1210_a3b", RVIZ="0")
    assert [g[2] for g in _legs(lines)[1::4]] == [A3, RPP]
    assert not [ln for ln in lines if "rviz_pc.sh" in ln]
    assert any("bag_record.sh start pode2 1210_a3b" in ln for ln in lines)


def test_bad_values_are_refused():
    for extra in ({"DRY": "yes"}, {"RVIZ": "2"}, {"TAG": "a b"}, {"BLOCKS": "0"}, {"BLOCKS": "7"},
                  {"DRY_TEMP": "hot"}):
        run, _ = _dry(**extra)
        assert run.returncode == 2, extra


def test_hot_robot_dry_exits_2_and_starts_nothing():
    run, lines = _dry(DRY_TEMP="70.1")
    assert run.returncode == 2, run.stdout + run.stderr
    assert [ln for ln in lines if ln.startswith(("[robot] ", "[pc] "))] == ["[robot] vcgencmd measure_temp"]
    run, _ = _dry(DRY_TEMP="70.0")
    assert run.returncode == 0


def test_hot_robot_real_mode_with_fake_ssh_exits_2_and_starts_nothing(tmp_path):
    fake = tmp_path / "bin"
    fake.mkdir()
    for tool in ("ssh", "scp", "ros2", "ss"):
        (fake / tool).write_text(
            f'#!/bin/bash\necho "{tool} $*" >> "{tmp_path}/calls.log"\n'
            'case "$*" in *measure_temp*) echo "temp=72.5\'C" ;; esac\nexit 0\n')
        (fake / tool).chmod(0o755)
    env = {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path), "OUT_DIR": str(tmp_path / "runs"),
           "TAG": "hot_test"}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    assert run.returncode == 2, run.stdout + run.stderr
    assert "72.5" in run.stdout
    calls = (tmp_path / "calls.log").read_text().splitlines()
    remote = [c for c in calls if c.startswith("ssh ") and " -fN " not in c and " -O exit " not in c]
    assert len(remote) == 1 and "vcgencmd measure_temp" in remote[0]
    assert not [c for c in calls if re.search(r"start\.sh|bag_record|cpu_log|^ros2 |^scp ", c)]
    # ControlMaster 연결 하나를 열고 닫는다
    assert sum(" -fN " in c and "ControlMaster=yes" in c for c in calls) == 1
    assert sum(" -O exit " in c for c in calls) == 1
    assert "ControlPath=" in remote[0]


def test_tree_check_failure_stops():
    src = SCRIPT.read_text()
    assert re.search(r'tree=\$\(timeout 15 ros2 param get .*default_nav_to_pose_bt_xml 2>&1\) \\\n\s+\|\| die', src)
    assert 'grep -q nav2_tree_mppi_a3_ <<<"$tree" || die' in src


def test_started_only_after_bag_start():
    src = SCRIPT.read_text()
    bag = src.index('./bag_record.sh start $NS $TAG" || die')
    assert src.index("\nstarted=1\n") > bag


def test_no_robot_ssh_after_driving_starts():
    src = SCRIPT.read_text()
    drive = src[src.index("# ---- 주행:"):]
    assert "rs " not in drive and "health" not in drive
    leg = src[src.index("leg() {"):src.index("\n}\n", src.index("leg() {"))]
    assert "rs " not in leg


def test_robot_ssh_gives_up_on_a_dead_connection():
    src = SCRIPT.read_text()
    line = next(ln for ln in src.splitlines() if ln.startswith("SSH_OPTS=("))
    for opt in ("BatchMode=yes", "ConnectTimeout=5", "ServerAliveInterval=5", "ServerAliveCountMax=3"):
        assert opt in line


def test_watchers_stay_in_run_group():
    src = SCRIPT.read_text()
    assert re.search(r"timeout --foreground -s INT .+? ros2 topic echo --once", src)
    assert 'stop_watches "${pids[@]}"' in src


# ---- 시작 판정 표식: 한 TAG에 한 판, 이 판에서 본 것만 ----
def _fake_robot(tmp_path):
    fake = tmp_path / "bin"
    fake.mkdir()
    for tool in ("ssh", "scp", "ros2", "ss"):
        (fake / tool).write_text(f'#!/bin/bash\necho "{tool} $*" >> "{tmp_path}/calls.log"\nexit 0\n')
        (fake / tool).chmod(0o755)
    return {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path), "OUT_DIR": str(tmp_path / "runs"),
            "TAG": "dup"}


def test_old_marks_refuse_a_rerun_with_the_same_tag(tmp_path):
    for mark in ("idle_dup.txt", "launch_dup.txt"):
        case = tmp_path / mark.split(".")[0]
        case.mkdir()
        env = _fake_robot(case)
        (case / "runs").mkdir()
        (case / "runs" / mark).write_text("old\n")
        run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
        assert run.returncode == 1, run.stdout + run.stderr
        assert "이미 있다" in run.stdout and mark in run.stdout
        assert not (case / "calls.log").exists()


def test_idle_mark_is_written_as_soon_as_idle_is_seen():
    # IDLE을 본 판은 같은 조회의 실패 줄이나 그 뒤 controller · 트리 확인 실패로 멈춰도 IDLE=0이다
    src = SCRIPT.read_text()
    mark = src.index('[ "$st" = IDLE ] && echo "$RUN_ID $(date +%T)" > "$idle_mark"')
    fail = src.index('rs \'grep -q -E "Failed to load|process has died"')
    ok = src.index('[ "$st" = IDLE ] && { ok=1; break; }')
    drive = src.index('select_ctl "$RPP"\nleg 0 ')
    assert mark < fail < ok < drive
    assert src.count('> "$idle_mark"') == 1


def test_marks_carry_the_run_id_and_bad_ids_are_refused():
    src = SCRIPT.read_text()
    assert 'echo "$RUN_ID $out/$(basename "$launch")" > "$launch_mark"' in src
    run, lines = _dry(RUN_ID="r1")
    assert run.returncode == 0 and any("실행 번호 r1" in ln for ln in lines)
    for bad in ("a b", "x;y", ""):
        run, _ = _dry(RUN_ID=bad)
        assert run.returncode == 2, bad


def test_launch_mark_names_only_a_new_launch_log_of_this_run():
    src = SCRIPT.read_text()
    before = src.index("launch_before=$(rs 'ls -t logs/launch_*.log 2> /dev/null | head -1') \\\n"
                       "  || die")
    launched = src.index("\nlaunched=1\n")
    start = src.index('rs "MPPI_A3=1 ./start.sh')
    assert before < launched < start
    body = src[src.index("cleanup() {"):src.index("trap cleanup EXIT")]
    assert '[ "$launched" = 1 ] && [ "$launch" != "$launch_before" ] && [ "$fresh" = 1 ]' in body
    # 가져오기가 끝까지 성공한 로그만(중간에 끊긴 scp는 덜 받은 파일을 남긴다)
    assert 'scp -q "${SSH_OPTS[@]}" "$R:nav2fleet_real/$launch" "$out/" && fetched=1' in body
    assert '[ "$fetched" = 1 ]' in body
    # 가져오기 전에 같은 이름의 PC 파일이 없어야 이 판에서 가져온 로그다
    assert body.index('[ -e "$out/$(basename "$launch")" ] || fresh=1') < body.index("scp")
    assert body.index("scp") < body.index('> "$launch_mark"')


def test_dry_run_leaves_no_marks():
    _, lines = _dry()
    assert not any("idle_" in ln or "launch_dup" in ln for ln in lines)
    assert not list((HERE.parent / "runs").glob("idle_*")) if (HERE.parent / "runs").exists() else True
