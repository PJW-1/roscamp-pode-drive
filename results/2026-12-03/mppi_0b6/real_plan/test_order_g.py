"""scripts/order_g.sh 미리 돌리기(DRY=1) 시험. 로봇 · ROS 없이 명령 순서만 본다.
  python3 -m pytest -q results/2026-12-03/mppi_0b6/real_plan/test_order_g.py
"""
import os
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / "scripts" / "order_g.sh"


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


def _at(lines, text):
    hits = [i for i, line in enumerate(lines) if text in line]
    assert hits, text
    return hits[0]


def test_dry_run_order_bag_start_checks_select_fleet_then_stop():
    run, lines = _dry()
    assert run.returncode == 0, run.stdout + run.stderr
    order = ["bag_record.sh start pode2 1203_g_order", "DOCK_STUB=1 MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708",
             "default_nav_to_pose_bt_xml", "controller_selector std_msgs/msg/String {data: FollowPathMPPI_G}",
             "FollowPathMPPI_G/compute_ms", "ros2 launch iponic_bringup pc.launch.py",
             "manage_nodes", "./stop.sh", "bag_record.sh stop", "scp"]
    at = [_at(lines, text) for text in order]
    assert at == sorted(at), list(zip(order, at))


def test_cleanup_stops_the_robot_before_anything_slow():
    # 정리는 PAUSE(10 s 제한) 다음 바로 stop.sh다. selector 되돌림을 기다리지 않는다(스택을 내리면 기본 RPP로 돌아온다)
    _, lines = _dry()
    down = lines[_at(lines, "== 내리는 중"):]
    assert "timeout 10 ros2 service call" in down[1] and "manage_nodes" in down[1]
    assert "./stop.sh" in down[2]
    assert not any("controller_selector" in line for line in down)


def test_selector_waits_for_the_tree_subscriber():
    src = SCRIPT.read_text()
    line = next(l for l in src.splitlines() if "ros2 topic pub" in l and "echo" not in l)
    assert "--once -w 1" in line and "transient_local" in line


def test_health_watch_and_exit_code():
    src = SCRIPT.read_text()
    assert "health_watch" in src and "get_throttled" in src and "over_slow=[1-9]" in src
    assert "kill -INT 0" in src
    assert 'exit "$frc"' in src


def test_bad_values_are_refused():
    for extra in ({"DRY": "2"}, {"TAG": "a b"}, {"NS": "Pode2"}, {"RVIZ": "x"}):
        run, _ = _dry(**extra)
        assert run.returncode == 2, extra


def test_over_slow_stop_can_be_turned_off_only_by_name():
    # 50 ms 초과에 멈추는 것은 기본이다. OVER_SLOW_STOP=0(사용자 결정)일 때만 적기만 하고 계속 간다. 쓰로틀 비트는 늘 멈춘다
    src = SCRIPT.read_text()
    assert "OVER_SLOW_STOP=${OVER_SLOW_STOP:-1}" in src
    watch = src[src.index("health_watch() {"):src.index("\n}\n", src.index("health_watch() {"))]
    assert 'if [ "$OVER_SLOW_STOP" = 1 ]; then' in watch and "kill -INT 0" in watch
    throttle = next(l for l in watch.splitlines() if "쓰로틀 비트" in l)
    assert "kill -INT 0" in throttle and "OVER_SLOW_STOP" not in throttle
    run, _ = _dry(OVER_SLOW_STOP="2")
    assert run.returncode == 2
    run, lines = _dry(OVER_SLOW_STOP="0")
    assert run.returncode == 0 and any("50 ms 초과에 멈추지 않는다" in line for line in lines)
