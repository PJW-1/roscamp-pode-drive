"""scripts/run_g.sh 미리 돌리기(DRY=1) 시험. 로봇 · ROS 없이 명령 순서만 본다.
  python3 -m pytest -q results/2026-12-03/mppi_0b6/real_plan/test_run_g.py
"""
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / "scripts" / "run_g.sh"
sys.path.insert(0, str(HERE.parents[3] / "tools" / "nav_bench"))
import metrics  # noqa: E402

CTLS = ["FollowPathMPPI", "FollowPathMPPI_G", "FollowPathGoal"]


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


def test_script_parses():
    assert subprocess.run(["bash", "-n", str(SCRIPT)]).returncode == 0
    assert subprocess.run(["bash", "-n", str(HERE / "scripts" / "pc_sim_dry.sh")]).returncode == 0


def test_dry_run_touches_nothing_and_exits_zero():
    before = sorted(p.name for p in HERE.iterdir())
    run, lines = _dry()
    assert run.returncode == 0, run.stdout + run.stderr
    assert sorted(p.name for p in HERE.iterdir()) == before  # runs/ · robot/를 만들지 않는다
    # 실제로 ssh · scp를 부르지 않는다(모든 원격 · PC 명령은 출력 줄이다)
    assert not [ln for ln in lines if ln.startswith("ssh ")]


def test_dry_run_legs_alternate_with_10_counted_legs_each_in_run_order():
    _, lines = _dry()
    legs = [re.match(r"구간 (\d+) 묶음 (\d+) (\S+) (\S+) -> ", ln) for ln in lines]
    legs = [m.groups() for m in legs if m]
    assert len(legs) == 31
    assert legs[0][2:] == ("FollowPathGoal", "start")
    counted = legs[1:]
    for ctl in CTLS:
        assert sum(1 for leg in counted if leg[2] == ctl) == 10
    blocks = [counted[i][2] for i in range(0, 30, 2)]
    want = [c for r in range(5) for c in metrics.run_order(r, CTLS)]
    assert blocks == want
    assert [leg[3] for leg in counted] == ["to_e3", "to_oout"] * 15
    sends = [ln for ln in lines if "ros2 action send_goal /pode2/navigate_to_pose" in ln]
    assert len(sends) == 31


def test_dry_run_selects_before_every_block_and_returns_to_rpp_at_the_end():
    _, lines = _dry()
    marks = [ln for ln in lines if ln.startswith("고름: ") or re.match(r"구간 \d+ 묶음", ln)]
    # 출발 구간 앞에 RPP, 묶음마다 두 구간 앞에 그 controller
    assert marks[0] == "고름: FollowPathGoal"
    for i in range(15):
        sel, a, b = marks[2 + 3 * i: 5 + 3 * i]
        ctl = sel.split(": ")[1]
        assert f" {ctl} to_e3 " in a and f" {ctl} to_oout " in b
    pubs = [ln for ln in lines if "/pode2/controller_selector" in ln]
    assert len(pubs) == 17 and "{data: FollowPathGoal}" in pubs[-1]


def test_dry_run_order_bag_start_rviz_drive_pause_stop_fetch():
    _, lines = _dry()

    def at(text):
        found = [i for i, ln in enumerate(lines) if text in ln]
        assert found, text
        return found[0]

    bag = at("BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start pode2 1203_g")
    start = at("MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708 0.12")
    rviz = at("RVIZ_MPPI=1 ")
    first = at("ros2 action send_goal")
    pause = at("{command: 1}")
    stop = at("./stop.sh")
    bag_stop = at("./bag_record.sh stop")
    fetch = at("scp -q -r pinky@192.168.0.201:nav2fleet_real/bags/1203_g")
    assert bag < start < rviz < first < pause < stop < bag_stop < fetch
    assert at("cpu_log.py") < start
    assert "--interval 1 --all --split --match component_container" in lines[at("cpu_log.py")]
    for ctl in ("FollowPathMPPI", "FollowPathMPPI_G"):
        assert any("timing_report.py" in ln and f"--controller {ctl} " in ln for ln in lines)
    assert any("g_valid.py" in ln for ln in lines) and any("real_legs.py" in ln for ln in lines)


def test_rviz_off_has_no_rviz_line_and_tag_is_used():
    _, lines = _dry(RVIZ="0", TAG="1204_g")
    assert not [ln for ln in lines if "rviz_pc.sh" in ln]
    assert any("bag_record.sh start pode2 1204_g" in ln for ln in lines)


def test_bad_values_are_refused():
    for extra in ({"DRY": "yes"}, {"RVIZ": "2"}, {"TAG": "a b"}):
        run, _ = _dry(**extra)
        assert run.returncode == 2


# ---- PC_SIM=1: PC 명령은 실제로(가짜 ros2), 로봇 명령은 출력만 ----
FAKE_ROS2 = r"""#!/bin/bash
echo "ros2 $*" >> "$FAKE/ros2.log"
case "$1 $2" in
  "topic pub")
    for a in "$@"; do case $a in "{data: "*) sel=${a#\{data: }; SELECT ;; esac; done ;;
  "topic echo")
    ctl=$(sed -n 's|^/[a-z0-9_]*/\(.*\)/compute_ms$|\1|p' <<<"$4")
    if [ "$ctl" = "$(cat "$FAKE/sel" 2>/dev/null)" ]; then echo "data: 9.0"; exit 0; fi
    trap 'exit 130' INT; while true; do sleep 0.05; done ;;
  "action send_goal") sleep 0.3; echo "Goal finished with status: SUCCEEDED" ;;
  "param get")
    case $3 in
      */controller_server) echo "String values are: ['FollowPath', 'FollowPathGoal', 'FollowPathMPPI', 'FollowPathMPPI_G']" ;;
      *) echo "String value is: /x/bt/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml" ;;
    esac ;;
  "service call") echo "response: ok" ;;
esac
exit 0
"""
REMEMBER = 'echo "${sel%\\}}" > "$FAKE/sel"'


def _pc_sim(tmp_path, remember=REMEMBER, **extra):
    fake = tmp_path / "bin"
    fake.mkdir(parents=True)
    (fake / "ros2").write_text(FAKE_ROS2.replace("SELECT", remember))
    for tool in ("ssh", "scp", "rsync", "ping"):
        (fake / tool).write_text(f'#!/bin/bash\necho "{tool} $*" >> "{tmp_path}/net.log"\nexit 0\n')
    for f in fake.iterdir():
        f.chmod(0o755)
    out = tmp_path / "out"
    env = {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path), "FAKE": str(tmp_path),
           "PC_SIM": "1", "NS": "pode1", "BLOCKS": "3", "TAG": "pcsim", "OUT_DIR": str(out),
           "ROS_DOMAIN_ID": "67", **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=120)
    return run, out


def test_pc_sim_runs_pc_commands_and_never_calls_the_robot(tmp_path):
    run, out = _pc_sim(tmp_path)
    assert run.returncode == 0, run.stdout + run.stderr
    assert not (tmp_path / "net.log").exists()  # ssh · scp · rsync · ping 0번
    calls = (tmp_path / "ros2.log").read_text()
    assert "192.168.0." not in calls
    got = [r.split(",") for r in (out / "legs_pcsim.csv").read_text().splitlines()[1:]]
    assert [g[4] for g in got] == ["FollowPathGoal"] + [c for c in CTLS for _ in (0, 1)]
    assert all(g[9] == "SUCCEEDED" and g[11] == "ok" for g in got)
    sel = [ln for ln in calls.splitlines() if "/pode1/controller_selector" in ln]
    assert len(sel) == 5 and "{data: FollowPathGoal}" in sel[-1]
    assert sum("manage_nodes" in ln and "{command: 1}" in ln for ln in calls.splitlines()) == 1
    assert "rviz" not in run.stdout.lower()
    assert "[robot] MPPI_G=1 ./start.sh pode1" in run.stdout  # 로봇 명령은 출력 줄로만


def test_pc_sim_stops_when_the_selected_controller_did_not_run(tmp_path):
    # 고르기가 먹지 않으면(가짜가 늘 RPP를 기억) L1 구간에서 멈춘다
    run, _ = _pc_sim(tmp_path, remember='echo FollowPathGoal > "$FAKE/sel"')
    assert run.returncode == 1
    assert "missing:FollowPathMPPI" in run.stdout
    assert not (tmp_path / "net.log").exists()


def test_pc_sim_refuses_bad_values(tmp_path):
    for i, extra in enumerate(({"BLOCKS": "0"}, {"BLOCKS": "16"}, {"NS": "Pode 1"},
                               {"DRY": "1"}, {"PC_SIM": "2"})):
        run, _ = _pc_sim(tmp_path / f"c{i}", **extra)
        assert run.returncode == 2, extra


def test_watchers_stay_in_run_group():
    # 바깥 timeout이 run_g.sh 그룹에 보내는 신호가 지켜보기에도 닿아야 한다(--foreground)
    src = SCRIPT.read_text()
    assert re.search(r"timeout --foreground -s INT .+? ros2 topic echo --once", src)


def test_pc_sim_dry_bounds_analysis_and_counts_g_valid():
    src = (HERE / "scripts" / "pc_sim_dry.sh").read_text()
    assert re.search(r"timeout \S+ ros2 pkg prefix pode_delay_comp", src)
    assert re.search(r"timeout .+? python3 \"\$plan/real_legs.py\"", src)
    assert re.search(r"timeout .+? python3 \"\$REPO/results/.*/g_valid.py\"", src)
    assert '[ "$grc" = 0 ]' in src.splitlines()[-1]


def test_robot_ssh_gives_up_on_a_dead_connection():
    # 연결된 뒤 응답이 끊기면 15 s쯤 뒤 ssh가 끝나야 한다(정리 단계가 끝없이 기다리지 않게)
    src = SCRIPT.read_text()
    line = next(l for l in src.splitlines() if l.strip().startswith("ssh "))
    assert "-o ServerAliveInterval=5" in line and "-o ServerAliveCountMax=3" in line
    assert "-o ConnectTimeout=5" in line and "-o BatchMode=yes" in line


def _stop_watches_src():
    src = SCRIPT.read_text()
    start = src.index("stop_watches() {")
    return src[start:src.index("\n}\n", start) + 3]


def test_watchers_are_killed_if_they_ignore_int(tmp_path):
    # 지켜보기(timeout 아래 자식)가 INT를 무시해도 4 s 안에 둘 다 없어지고 그 뒤 출력 파일에 더 쓰지 않는다.
    # 순서대로가 아니라 한꺼번에 끝낸다(두 번째가 3 s 더 지켜보지 않게)
    stubborn = "trap '' INT; echo \\$\\$ > \\$0; while :; do sleep 0.2; done"
    body = _stop_watches_src() + f"""
timeout --foreground -s INT 60 bash -c "{stubborn}" {tmp_path}/a.pid &
p1=$!
timeout --foreground -s INT 60 bash -c "{stubborn}" {tmp_path}/b.pid &
p2=$!
sleep 0.5
t0=$(date +%s.%N)
stop_watches $p1 $p2
echo "took $(echo "$(date +%s.%N) - $t0" | bc)"
for f in {tmp_path}/a.pid {tmp_path}/b.pid; do
  [ -s $f ] || echo "alive: no pid file $f"
  kill -0 "$(cat $f)" 2> /dev/null && echo "alive $f"
done
kill -0 $p1 2> /dev/null && echo "alive timeout"
true
"""
    run = subprocess.run(["bash", "-c", body], capture_output=True, text=True, timeout=30)
    assert "alive" not in run.stdout, run.stdout + run.stderr
    took = float(re.search(r"took (\S+)", run.stdout).group(1))
    assert 2.5 < took < 4.5, run.stdout


def test_watchers_that_end_on_int_are_not_killed_and_a_finished_pid_is_left_alone(tmp_path):
    # INT에 끝나는 지켜보기는 바로 끝난다. 이미 끝난 pid(다른 프로세스가 다시 쓸 수 있다)에는 신호를 보내지 않는다
    body = _stop_watches_src() + f"""
true &
gone=$!
wait $gone
sleep 300 &
other=$!
disown $other
timeout --foreground -s INT 60 sleep 60 &
p1=$!
sleep 0.3
t0=$(date +%s.%N)
stop_watches $p1 $gone $other
echo "took $(echo "$(date +%s.%N) - $t0" | bc)"
kill -0 $other 2> /dev/null && echo "other survives"
kill $other
"""
    run = subprocess.run(["bash", "-c", body], capture_output=True, text=True, timeout=30)
    assert "other survives" in run.stdout, run.stdout + run.stderr
    assert float(re.search(r"took (\S+)", run.stdout).group(1)) < 1.5, run.stdout


def test_a_stopped_watcher_is_killed_and_does_not_hang(tmp_path):
    # 멈춘(SIGSTOP) 지켜보기도 3 s 뒤 KILL한다(wait가 끝없이 기다리지 않게)
    body = _stop_watches_src() + """
timeout --foreground -s INT 60 sleep 60 &
p1=$!
sleep 0.3
kill -STOP $p1
sleep 0.2
t0=$(date +%s.%N)
stop_watches $p1
echo "took $(echo "$(date +%s.%N) - $t0" | bc)"
kill -0 $p1 2> /dev/null && echo "alive timeout"
true
"""
    run = subprocess.run(["bash", "-c", body], capture_output=True, text=True, timeout=30)
    assert "alive" not in run.stdout, run.stdout + run.stderr
    assert float(re.search(r"took (\S+)", run.stdout).group(1)) < 4.5, run.stdout


def test_run_leg_stops_all_watchers_at_once():
    src = SCRIPT.read_text()
    assert 'stop_watches "${pids[@]}"' in src
    assert "stop_watch " not in src
