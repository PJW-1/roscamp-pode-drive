"""단계 A 도구 시험. ROS를 source하고 이 폴더에서 python3 -m pytest -q test_step_a.py"""
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import judge_step_a as js
import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
KIT = HERE.parents[3] / "tools" / "real_pode"
REAL = Path.home() / "ros2camp/loc_ekf_1217/bags/fix1_pode1"
FIELD = js.tr.Field()

# ---- judge_step_a: 지도에서 만든 스캔 ----
START = np.array([0.70, 0.19, 0.0])


def made(turn_k=1.03, dist_k=0.98, gyro_k=1.035, move=True, scale=(1.0, 0.0), amcl=False):
    """4 s 섬 → 왼쪽 한 바퀴 → 2 s 섬 → 오른쪽 한 바퀴 → 2 s 섬 → 1 m 직진 → 2 s 섬. 바퀴 · 자이로는 배율만큼 틀리게 잰다."""
    w, v, spin, go = 1.0, 0.12, 2 * math.pi, 1 / 0.12
    cut = np.cumsum([0, 4, spin, 2, spin, 2, go, 2])
    t = np.arange(0, cut[-1], 1 / 30)
    part = np.searchsorted(cut, t, "right") - 1
    ww = np.where(part == 1, w, np.where(part == 3, -w, 0.0)) * move
    vv = np.where(part == 5, v, 0.0) * move
    true_yaw = np.interp(t, cut, np.array([0, 0, spin, spin, 0, 0, 0, 0]) * move)
    true_x = np.interp(t, cut, np.array([0, 0, 0, 0, 0, 0, 1.0, 1.0]) * move)
    odom = np.zeros((len(t), 7))
    odom[:, 0] = odom[:, 6] = 100 + t
    odom[:, 1], odom[:, 3] = dist_k * true_x, js.bd.wrap(turn_k * true_yaw)
    odom[:, 4], odom[:, 5] = dist_k * vv, turn_k * ww
    imu = np.zeros((len(t), 9))
    imu[:, 0], imu[:, 3] = 100 + t, gyro_k * ww
    m = 360
    f, head = np.arange(m) / m, (-math.pi, 2 * math.pi / m)
    rg, st = [], []
    for t0 in np.arange(0.1, cut[-1] - 0.3, 0.1):
        tau = t0 + 0.1 * (1 - f)
        yaw, x = np.interp(tau, t, true_yaw), START[0] + np.interp(tau, t, true_x)
        a = head[0] + head[1] * np.arange(m) + math.pi
        ox, oy = x + js.tr.LIDAR_X * np.cos(yaw), START[1] + js.tr.LIDAR_X * np.sin(yaw)
        s = np.full(m, 0.05)
        for _ in range(150):
            s = s + np.maximum(FIELD.at(ox + s * np.cos(yaw + a), oy + s * np.sin(yaw + a))[0], 0)
        rg.append(scale[0] * s + scale[1])
        st.append((100 + t0, 0.1, 100 + t0 + 0.1))
    m2o = np.array([[99.0, *START, 99.0]]) if amcl else np.zeros((0, 5))
    return SimpleNamespace(odom=odom, scan_t=np.array(st), ranges=np.array(rg), head=np.array(head), m2o=m2o, imu=imu)


def rows_of(d, ns="pode1", fix=(1.0, 0.0)):
    T = js.truth(d, ns, START + [0.02, -0.01, 0.05], fix)[0]
    return [js.measure(d, T, *m) for m in js.moves(d)]


def test_wrong_wheels_are_measured():
    """바퀴가 회전을 3 % 크게, 거리를 2 % 짧게 잰 로봇."""
    rows = rows_of(made())
    assert [r["kind"] for r in rows] == ["left", "right", "straight"]
    for r, sign in zip(rows[:2], (1, -1)):
        assert math.degrees(r["lidar_turn"]) == pytest.approx(360 * sign, abs=1.0)
        assert r["wheel_turn"] / r["lidar_turn"] == pytest.approx(1.03, abs=0.004)
        assert r["gyro_turn"] / r["lidar_turn"] == pytest.approx(1.035, abs=0.004)
    assert rows[2]["lidar_dist"] == pytest.approx(1.0, abs=0.005)
    assert rows[2]["wheel_dist"] / rows[2]["lidar_dist"] == pytest.approx(0.98, abs=0.006)


def test_table_and_exit_state():
    out, bad = js.judge(made(amcl=True), "pode1", expect=("left", "right", "straight"), fix=(1.0, 0.0))
    text = "\n".join(out)
    assert not bad and js.NO not in text
    assert "| 왼쪽 회전 | 4.0 |" in text and "서 있던 구간" in text


def test_lidar_range_is_fitted_for_a_new_robot():
    d = made(scale=(1.02, -0.01))
    T, fix, how, first = js.truth(d, "pode3", START)
    assert how == "이 bag에서 맞춘 값" and first is not None
    r = js.measure(d, T, *js.moves(d)[2])
    assert r["lidar_dist"] == pytest.approx(1.0, abs=0.007)


def test_no_motion_is_not_a_zero():
    out, bad = js.judge(made(move=False), "pode1", START)
    assert bad and js.NO in out[0]


def test_expected_move_missing():
    d = made()
    d.odom = d.odom[d.odom[:, 0] < 113.0]  # 왼쪽 회전 뒤에 끊긴 bag
    out, bad = js.judge(d, "pode1", START, ("left", "right", "straight"), (1.0, 0.0))
    assert bad
    assert any(x.startswith("| 오른쪽 회전 | 재지 못함") for x in out)
    assert any(x.startswith("| 왼쪽 회전 | 4.0") for x in out)


def test_lidar_lost_during_the_move():
    d = made()
    gone = (d.scan_t[:, 0] > 105) & (d.scan_t[:, 0] < 114)
    d.ranges[gone] = np.inf
    out, bad = js.judge(d, "pode1", START, (), (1.0, 0.0))
    left = next(x for x in out if x.startswith("| 왼쪽 회전"))
    assert bad and left.count(js.NO) >= 3


def test_no_imu_is_said_and_does_not_fail():
    d = made()
    d.imu = np.zeros((0, 9))
    out, bad = js.judge(d, "pode1", START, (), (1.0, 0.0))
    assert not bad and "자이로: 재지 못함" in out[-1]


def test_empty_data_and_bad_bag(tmp_path, capsys):
    d = made()
    d.odom = np.zeros((0, 7))
    assert js.judge(d, "pode1", START)[1]
    assert js.judge(made(), "pode1")[1]  # AMCL tf도 --start도 없음
    assert js.main([str(tmp_path / "none"), "pode1"]) == 1
    assert js.NO in capsys.readouterr().out
    assert js.cpu_line(tmp_path / "none.csv")[1]


def test_cpu_summary(tmp_path):
    f = tmp_path / "cpu.csv"
    f.write_text("t_s,kind,pid,tid,name,cpu_pct,temp_c,throttled\n1,board,,,,40.0,60.1,0x0\n2,proc,1,1,x,90,,\n"
                 "3,board,,,,50.0,62.0,0x80008\n")
    line, bad = js.cpu_line(f)
    assert not bad and "45.0 %" in line and "60.1 ~ 62.0" in line and "0x0, 0x80008" in line


@pytest.mark.skipif(not REAL.exists(), reason="실제 bag이 이 PC에 없음")
def test_real_bag_part():
    """12-16 fix1 pode1의 첫 코너 셋. imu_check.py로 잰 전체 비율(바퀴 1.01대, 자이로 1.037)과 맞아야 한다."""
    d = js.bd.load(REAL, "pode1")
    t0 = d.odom[0, 0]
    for k in ("odom", "scan_t", "ranges", "imu"):
        a = getattr(d, k)
        at = d.scan_t[:, 0] if k == "ranges" else a[:, 0]
        if k == "scan_t":
            d.ranges = d.ranges[(at > t0 + 100) & (at < t0 + 130)]
        if k != "ranges":
            setattr(d, k, a[(at > t0 + 100) & (at < t0 + 130)])
    rows = [js.measure(d, js.truth(d, "pode1", None)[0], *m) for m in js.moves(d)]
    assert [r["kind"] for r in rows] == ["right", "left", "right"]
    assert all(1.0 < r["wheel_turn"] / r["lidar_turn"] < 1.03 for r in rows)
    assert all(1.02 < r["gyro_turn"] / r["lidar_turn"] < 1.05 for r in rows)


# ---- move.py: 가짜 로봇 ----
ENV = {k: v for k, v in os.environ.items()
       if k not in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "FASTRTPS_DEFAULT_PROFILES_FILE")}
ENV.update(ROS_DOMAIN_ID="76", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", PYTHONUNBUFFERED="1")
NS = "stepa"


class Robot:
    def __init__(self, tmp, *args, watchdog=True):
        self.log = tmp / "cmd.jsonl"
        self.procs = [subprocess.Popen([sys.executable, HERE / "fake_robot.py", NS, self.log, *map(str, args)], env=ENV)]
        if watchdog:
            self.procs.append(subprocess.Popen([sys.executable, KIT / "cmd_watchdog.py", f"/{NS}/cmd_vel"], env=ENV))
        self.move = None

    def start(self, *args):
        self.move = subprocess.Popen([sys.executable, HERE / "move.py", "--ns", NS, *args], env=ENV, text=True,
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        return self.move

    def run(self, *args):
        assert subprocess.run([sys.executable, HERE / "move.py", "--ns", NS, "wait", "--timeout", "30"], env=ENV).returncode == 0
        p = self.start(*args)
        out = p.communicate(timeout=90)[0]
        time.sleep(0.6)
        print(out)
        return p.returncode, out

    def cmds(self):
        return [json.loads(x) for x in self.log.read_text().splitlines()] if self.log.exists() else []

    def wait_moving(self, v=0.08):
        end = time.time() + 30
        while time.time() < end:
            c = self.cmds()
            if c and abs(c[-1]["v"]) + abs(c[-1]["w"]) >= v:
                return
            time.sleep(0.05)
        raise AssertionError("움직이지 않음")

    def close(self):
        for p in [self.move, *self.procs]:
            if p and p.poll() is None:
                p.terminate()
                try:
                    p.wait(5)
                except subprocess.TimeoutExpired:
                    p.kill()


@pytest.fixture
def robot(tmp_path):
    made_ = []

    def make(*args, **kw):
        made_.append(Robot(tmp_path, *args, **kw))
        return made_[-1]
    yield make
    for r in made_:
        r.close()


def stopped(c):
    return c[-1]["v"] == 0 and c[-1]["w"] == 0


def test_straight_goes_one_metre(robot):
    r = robot()
    rc, out = r.run("--go", "straight")
    c = r.cmds()
    assert rc == 0 and "직진 끝" in out and stopped(c)
    assert c[-1]["x"] == pytest.approx(1.0, abs=0.02) and c[-1]["yaw"] == 0
    assert max(k["v"] for k in c) <= 0.12


def test_spin_goes_left_then_right(robot):
    r = robot()
    rc, out = r.run("--go", "spin", "--speed", "1.0")
    c = r.cmds()
    assert rc == 0 and "왼쪽 회전 끝" in out and "오른쪽 회전 끝" in out and stopped(c)
    assert math.degrees(max(k["yaw"] for k in c)) == pytest.approx(360, abs=6)
    assert math.degrees(c[-1]["yaw"]) == pytest.approx(0, abs=12)
    assert max(abs(k["w"]) for k in c) <= 1.0 and all(k["v"] == 0 for k in c)


def test_without_go_nothing_is_sent(robot):
    r = robot()
    rc, out = r.run("straight")
    assert rc == 0 and "검사만 함" in out and r.cmds() == []


def test_stops_before_a_box(robot):
    r = robot("--box", 0.6)
    rc, out = r.run("--go", "straight")
    c = r.cmds()
    assert rc == 1 and "앞이 막힘" in out and stopped(c)
    assert 0.25 < c[-1]["x"] < 0.6 - 0.085 - 0.04  # 몸 앞면이 상자에서 4 cm 넘게 떨어져 선다


@pytest.mark.parametrize("what", ["odom", "scan"])
def test_stops_when_data_stops(robot, what):
    r = robot("--mute", what, "--after", 0.2)
    rc, out = r.run("--go", "straight")
    c = r.cmds()
    assert rc == 1 and f"{what}이" in out and stopped(c) and c[-1]["x"] < 0.40


def test_stops_when_the_scan_reads_only_zeros(robot):
    r = robot("--mute", "zeros", "--after", 0.2)
    rc, out = r.run("--go", "straight")
    c = r.cmds()
    assert rc == 1 and "읽힌 빔이 0개" in out and stopped(c) and c[-1]["x"] < 0.40


@pytest.mark.parametrize("sig", [signal.SIGINT, signal.SIGTERM, signal.SIGHUP])
def test_stops_on_signal(robot, sig):
    r = robot()
    p = r.start("--go", "straight")
    r.wait_moving()
    t = time.time()
    p.send_signal(sig)
    out = p.communicate(timeout=10)[0]
    c = r.cmds()
    assert p.returncode == 1 and f"{sig.name} 받음" in out and stopped(c)
    assert next(k["t"] for k in c if k["t"] > t and k["v"] == 0) - t < 0.5
    assert sum(k["v"] == 0 for k in c) >= 5


def test_watchdog_stops_after_a_hard_kill(robot):
    r = robot()
    p = r.start("--go", "straight")
    r.wait_moving()
    p.kill()
    time.sleep(1.5)
    assert stopped(r.cmds())


def test_refuses_and_stops_for_others(robot):
    r = robot("--intruder", 0.1)
    rc, out = r.run("--go", "straight")
    assert rc == 1 and "다른 노드가 cmd_vel을 보냄" in out


def test_refuses_while_a_goal_runs(robot):
    r = robot("--goal")
    rc, out = r.run("--go", "straight")
    assert rc == 1 and "navigate_to_pose" in out and r.cmds() == []


def test_refuses_without_the_watchdog(robot):
    r = robot(watchdog=False)
    rc, out = r.run("--go", "straight")
    assert rc == 1 and "cmd_watchdog" in out and r.cmds() == []


# ---- run_step_a.sh: DRY와 가짜 ssh ----
FAKE_SSH = """#!/usr/bin/env bash
# 주소 다음의 명령을 가짜 로봇 집에서 돌린다
while [ $# -gt 0 ]; do case $1 in -o) shift 2 ;; -tt|-q) shift ;; *) break ;; esac; done
echo "ssh $1" >> "$FAKE/calls"; shift
HOME=$FAKE/home exec bash -c "$*"
"""
FAKE_SCP = """#!/usr/bin/env bash
a=(); while [ $# -gt 0 ]; do case $1 in -o) shift 2 ;; -q|-rq) shift ;; *) a+=("${1/#robot@test:/$FAKE/home/}"); shift ;; esac; done
echo "scp" >> "$FAKE/calls"; exec cp -r "${a[@]}"
"""
KIT_FILES = {
    "start.sh": 'echo "start $* JSP=$NO_JSP DS=$DISCOVERY_SERVER home=$HOME" | tee -a log; mkdir -p logs; [ ! -e bad ] || exit 1\n'
                'setsid sleep 60 > /dev/null 2>&1 < /dev/null & echo $! > logs/launch.pid; echo launch > logs/launch_1.log\n',
    "stop.sh": 'echo stop | tee -a log; kill $(cat logs/launch.pid) 2> /dev/null; true\n',
    "bag_record.sh": 'echo "bag $* IMU=$BAG_IMU" | tee -a log; if [ $1 = start ]; then mkdir -p logs bags/$3; echo mcap > bags/$3/$3_0.mcap\n'
                     'echo x > logs/bag_$3.log; setsid sleep 60 > /dev/null 2>&1 < /dev/null & echo "$! $3" > logs/bag.pid\n'
                     'else read -r p _ < logs/bag.pid; kill $p; fi\n',
    "env.sh": "",
    "cpu_log.py": 'import sys\nopen(sys.argv[2], "w").write("t_s,kind,pid,tid,name,cpu_pct,temp_c,throttled\\n1,board,,,,4,60,0x0\\n")\n',
}


@pytest.fixture
def kit(tmp_path):
    real = tmp_path / "home/ifp_test/nav2fleet_real"
    real.mkdir(parents=True)
    (tmp_path / "bin").mkdir()
    # move.py 대신: 인자만 찍는다
    (tmp_path / "src").mkdir()
    (tmp_path / "src/move.py").write_text('import sys\nprint("move", *sys.argv[1:])\n')
    (tmp_path / "src/run_step_a.sh").write_text((HERE / "run_step_a.sh").read_text())
    for name, text in {"ssh": FAKE_SSH, "scp": FAKE_SCP, "sleep": '#!/bin/sh\n[ "$1" = 60 ] && exec /bin/sleep 60\nexit 0\n',
                       "ps": '#!/bin/sh\n[ -z "$FAKE_PS" ] || echo "$FAKE_PS"\n', "vcgencmd": '#!/bin/sh\necho "fake $1"\n'}.items():
        (tmp_path / "bin" / name).write_text(text)
        (tmp_path / "bin" / name).chmod(0o755)
    for name, text in KIT_FILES.items():
        (real / name).write_text("#!/usr/bin/env bash\n" + text if name.endswith(".sh") and text else text)
        (real / name).chmod(0o755)

    def call(*args, **env):
        e = {**os.environ, "FAKE": str(tmp_path), "PATH": f"{tmp_path}/bin:{os.environ['PATH']}", "R": "robot@test", "DIR": "ifp_test",
             "TAG": "t1", "OUT": str(tmp_path / "out"), **env}
        p = subprocess.run(["bash", tmp_path / "src/run_step_a.sh", *args], env=e, text=True, capture_output=True, timeout=60)
        print(p.stdout, p.stderr)
        return p.returncode, p.stdout + p.stderr
    call.tmp, call.real = tmp_path, real
    yield call
    for f in ("launch.pid", "bag.pid"):
        if (real / "logs" / f).exists():
            subprocess.run(["kill", (real / "logs" / f).read_text().split()[0]], stderr=subprocess.DEVNULL)


def test_run_dry_calls_nothing(kit):
    for s in (["check"], ["stand"], ["straight", "--go"], ["spin", "--go"], ["stop"], ["fetch"], ["judge"]):
        rc, out = kit(*s, DRY="1")
        assert rc == 0 and "DRY:" in out, s
    assert not (kit.tmp / "calls").exists() and not (kit.tmp / "out").exists()


def test_run_whole_order(kit):
    rc, out = kit("stand")
    assert rc == 0, out
    log = (kit.real / "log").read_text()
    assert log.splitlines()[0] == "bag start pode3 t1 IMU=0"  # bag을 먼저 켠다
    assert f"start pode3 0.70 0.19 0.0000 JSP=1 DS=off home={kit.tmp}/home/ifp_test" in log
    assert "move --ns pode3 wait" in out
    rc, out = kit("straight")
    assert rc == 0 and "move --ns pode3 straight" in out
    rc, out = kit("spin", "--go")
    assert rc == 0 and "move --ns pode3 --go spin" in out
    rc, out = kit("stop")
    assert rc == 0 and (kit.real / "log").read_text().splitlines()[-2:] == ["stop", "bag stop IMU="]
    rc, out = kit("straight", "--go")
    assert rc == 1 and "우리 스택이 안 돈다" in out
    rc, out = kit("fetch")
    got = kit.tmp / "out/t1"
    assert rc == 0 and (got / "bag/t1_0.mcap.zst").exists() and (got / "cpu_t1.csv").exists() and (got / "launch.log").exists()
    assert kit("fetch")[0] == 1  # 덮어쓰지 않는다
    assert kit("stand")[0] == 1  # 같은 TAG는 다시 쓰지 않는다


def test_stop_needs_no_tag(kit):
    assert kit("stand")[0] == 0
    rc, out = kit("stop", TAG="")
    assert rc == 0 and (kit.real / "log").read_text().splitlines()[-2:] == ["stop", "bag stop IMU="]


def test_check_stops_for_another_stack(kit):
    rc, out = kit("stand", FAKE_PS="77 pinky ros2 launch ./real_pode.launch.py namespace:=pode1")
    assert rc == 1 and "다른 스택이 돌고 있다" in out and not (kit.real / "log").exists()


def test_failed_start_is_taken_down(kit):
    (kit.real / "bad").write_text("")
    rc, out = kit("stand")
    assert rc == 1 and "stand 실패: start.sh" in out
    assert (kit.real / "log").read_text().splitlines()[-1].startswith("bag stop")


@pytest.mark.parametrize("args,env", [(["go"], {}), (["check", "--go"], {}), (["stand"], {"TAG": ""}), (["stand"], {"NS": "a;b"}),
                                      (["stand"], {"START": "1 2"}), (["stand"], {"SWITCHES": "A=1; rm"}), ([], {})])
def test_bad_usage(kit, args, env):
    assert kit(*args, **env)[0] == 2
    assert not (kit.tmp / "calls").exists()
