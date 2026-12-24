"""실물 Pode 한 대 실행 묶음(tools/real_pode): 속도 파라미터, launch 인자 이름, 셸 스크립트."""
import ast
import copy
import math
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
KIT = ROOT / "tools" / "real_pode"
NAV2_SRC = ROOT / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
AVOID_SRC = ROOT / "pode" / "pode_avoidance" / "params" / "avoidance.yaml"
NAV2_LAUNCH = ROOT / "pode" / "pode_nav_config" / "launch" / "nav2.launch.py"
FSM_LAUNCH = ROOT / "pode" / "pode_fsm" / "launch" / "pode_fsm.launch.py"
FORWARD = ("FollowPath", "FollowPathThrough")
FIXED_LINE = ("FollowPath", "FollowPathThrough", "FollowPathReverse")
# 전역 costmap 지도 1 cm(arena_v7_a1, 2.5 cm arena_v7_a도 남김), 위치 추정 1 cm, keepout
MAPS = ("arena_v7_a", "arena_v7_a1", "arena_v7_fine", "arena_v7_keepout")
# 위치 추정도 v7 도면 1 cm 지도(시뮬과 같다). 옛 SLAM 지도는 map_fine 인자로 고른다
AMCL_MAP = "arena_v7_fine"
OLD_SLAM_MAP = "arena_real_slam"
LAUNCH_MAPS = ("arena_v7_a1", AMCL_MAP, "arena_v7_keepout")
# 실물 키트 지도 그림의 SHA-256. 지도를 일부러 바꿀 때만 같이 고친다
KIT_MAP_SHA256 = {
    "arena_v7.pgm": "6435e48dd37ec706cbb932955d23e069d9c3bdaa09e22dbe14ebc65aaf7545c3",
    "arena_v7_a.pgm": "c81b10325779080bfcc38970dbc7d84e63eeff39e1e1fdc8a3380e09b2ecc8df",
    "arena_v7_a1.pgm": "feac937f80c535fdd37d1397181b57a69a721f662285fca957c7e8d7aceb4e51",
    "arena_v7_fine.pgm": "feac937f80c535fdd37d1397181b57a69a721f662285fca957c7e8d7aceb4e51",
    "arena_v7_keepout.pgm": "47465681dcc4cd111cab448456a23c97f49cb8944a850654235ee16243f71e26",
    "arena_real_slam.pgm": "553e4be9dee15d25f480b5b5dfbb29c94b8f9d981cf7859d4f6a213ec78643d1",
}

sys.path.insert(0, str(KIT))


def _load(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def _make_params():
    import make_params
    return make_params


# ---- make_params.py ----
SPEED_SRC = ROOT / "pode" / "pode_nav_config" / "params" / "nav_speed.yaml"
TOP = _load(SPEED_SRC)["nav_speed_mps"]


@pytest.mark.parametrize("speed", [0.0, -0.1, TOP + 0.01, TOP + 0.00001, 0.00001, 1.0,
                                   float("nan"), float("inf")])
def test_make_params_refuses_bad_speed(tmp_path, speed):
    mp = _make_params()
    with pytest.raises(ValueError):
        mp.write_params(speed, tmp_path)
    assert not any(tmp_path.iterdir())


def test_make_params_cli_refuses_bad_speed(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.3",
                          "--out", str(tmp_path / "p")], capture_output=True, text=True)
    assert run.returncode != 0
    assert not (tmp_path / "p").exists()


@pytest.mark.parametrize("speed", [TOP, 0.05, 0.10])
def test_make_params_sets_forward_speeds_only(tmp_path, speed):
    mp = _make_params()
    mp.write_params(speed, tmp_path)
    nav, nav_src = _load(tmp_path / "nav2_params.yaml"), _load(NAV2_SRC)
    avoid, avoid_src = _load(tmp_path / "avoidance.yaml"), _load(AVOID_SRC)
    ctl = nav["controller_server"]["ros__parameters"]
    for name in FORWARD:
        assert ctl[name]["desired_linear_vel"] == pytest.approx(speed)
    assert "FollowPathMPPI" not in ctl["controller_plugins"]
    assert ctl["FollowPathReverse"]["desired_linear_vel"] == pytest.approx(0.05)
    assert avoid["follow_path_goal"]["desired_linear_vel"] == pytest.approx(speed)
    # 그 밖의 값은 저장소와 같다
    want = copy.deepcopy(nav_src)
    for name in FORWARD:
        want["controller_server"]["ros__parameters"][name]["desired_linear_vel"] = speed
    for name in FIXED_LINE:
        want["controller_server"]["ros__parameters"][name]["use_collision_detection"] = False
    assert nav == want
    want = copy.deepcopy(avoid_src)
    want["follow_path_goal"]["desired_linear_vel"] = speed
    assert avoid == want


def test_make_params_keeps_comments(tmp_path):
    mp = _make_params()
    mp.write_params(0.12, tmp_path)
    for out, src in (("nav2_params.yaml", NAV2_SRC), ("avoidance.yaml", AVOID_SRC)):
        got = (tmp_path / out).read_text(encoding="utf-8").splitlines()
        orig = src.read_text(encoding="utf-8").splitlines()
        assert len(got) == len(orig)
        changed = [i for i, (a, b) in enumerate(zip(got, orig, strict=True)) if a != b]
        assert all("desired_linear_vel" in got[i] or "use_collision_detection" in got[i]
                   for i in changed)
        assert len(changed) == (5 if out == "nav2_params.yaml" else 1)


# ---- 고정 경로 충돌 검사(FIXED_LINE_CHECK) ----
def test_make_params_fixed_line_check_off_by_default(tmp_path):
    mp = _make_params()
    mp.write_params(0.12, tmp_path)
    ctl = _load(tmp_path / "nav2_params.yaml")["controller_server"]["ros__parameters"]
    for name in FIXED_LINE:
        assert ctl[name]["use_collision_detection"] is False
    # 마당 goal(FollowPathGoal)은 그대로 켜 둔다
    assert _load(tmp_path / "avoidance.yaml")["follow_path_goal"]["use_collision_detection"] is True
    assert _load(AVOID_SRC)["follow_path_goal"]["use_collision_detection"] is True


def test_make_params_fixed_line_check_flag_keeps_true(tmp_path):
    mp = _make_params()
    mp.write_params(0.12, tmp_path, fixed_line_check=True)
    ctl = _load(tmp_path / "nav2_params.yaml")["controller_server"]["ros__parameters"]
    for name in FIXED_LINE:
        assert ctl[name]["use_collision_detection"] is True
    assert _load(tmp_path / "avoidance.yaml")["follow_path_goal"]["use_collision_detection"] is True


@pytest.mark.parametrize("flag,word", [([], "off"), (["--fixed-line-check"], "on")])
def test_make_params_cli_fixed_line_check(tmp_path, flag, word):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path / "p"), *flag], capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    lines = [ln for ln in run.stdout.splitlines() if "fixed-line check" in ln]
    assert len(lines) == 1 and lines[0].endswith(word)
    ctl = _load(tmp_path / "p" / "nav2_params.yaml")["controller_server"]["ros__parameters"]
    assert all(ctl[n]["use_collision_detection"] is (word == "on") for n in FIXED_LINE)


@pytest.mark.parametrize("flag", [True, False])
def test_make_params_fixed_line_check_writes_explicit_value(tmp_path, flag):
    # 원본이 반대 값이어도 플래그대로 세 키를 명시해서 쓴다
    src = tmp_path / "src.yaml"
    text = NAV2_SRC.read_text(encoding="utf-8")
    src.write_text(text.replace("use_collision_detection: true",
                                f"use_collision_detection: {str(not flag).lower()}"),
                   encoding="utf-8")
    mp = _make_params()
    mp.write_params(0.12, tmp_path / "o", nav2_src=src, fixed_line_check=flag)
    ctl = _load(tmp_path / "o" / "nav2_params.yaml")["controller_server"]["ros__parameters"]
    for name in FIXED_LINE:
        assert ctl[name]["use_collision_detection"] is flag


def test_make_params_cli_writes_and_speed_of_reads(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path / "p")], capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    mp = _make_params()
    assert mp.speed_of(tmp_path / "p" / "nav2_params.yaml") == pytest.approx(0.12)


def test_horizon_cap_follows_params(tmp_path):
    mp = _make_params()
    mp.write_params(0.12, tmp_path)
    params = tmp_path / "nav2_params.yaml"
    assert float(mp.horizon_cap("", params)) == pytest.approx(0.12)
    assert float(mp.horizon_cap("0.10", params)) == pytest.approx(0.10)
    with pytest.raises(ValueError):
        mp.horizon_cap("0.20", params)  # 컨트롤러 속도보다 크면 안 된다
    with pytest.raises(ValueError):
        mp.horizon_cap("abc", params)


def test_speed_of_without_params_says_what_to_run(tmp_path):
    mp = _make_params()
    with pytest.raises(FileNotFoundError, match="make_params"):
        mp.speed_of(tmp_path / "nav2_params.yaml")


# ---- real_pode.launch.py: 지금 패키지의 인자 이름 ----
def _declared(path):
    return set(re.findall(r'DeclareLaunchArgument\(\s*"([a-z_]+)"', path.read_text("utf-8")))


def _constant(name):
    tree = ast.parse((KIT / "real_pode.launch.py").read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f"{name} not in real_pode.launch.py")


def test_nav2_arguments_exist_in_current_launch():
    passed = set(_constant("NAV2_ARGS"))
    assert passed <= _declared(NAV2_LAUNCH)
    assert {"namespace", "use_sim_time", "map", "map_fine", "keepout_mask", "params_file",
            "avoidance_params_file", "initial_x", "initial_y", "initial_yaw",
            "peer_obstacles", "peer_robots", "log_level", "use_composition", "plan_keep",
            "bt_after_plan_keep", "plan_keep_timed"} <= passed


def test_fsm_arguments_exist_in_current_launch():
    passed = set(_constant("FSM_ARGS"))
    assert passed <= _declared(FSM_LAUNCH)
    assert {"namespace", "use_sim_time", "heartbeat_timeout_s", "through_controller_id",
            "horizon_cap_mps"} <= passed


def _need_launch():
    # launch 계열이 없으면 이 시험들은 건너뛴다
    for name in ("launch", "launch_ros", "ament_index_python"):
        pytest.importorskip(name)


def _fsm_actions(dock_aside, follow_wall="false", battery_topic="", battery_type="BatteryState",
                 loc_trust="true", plan_keep="true", pose_relay="false", lean_timers="false",
                 **given_args):
    # _fsm()이 돌려주는 액션 목록(패키지 설치 없이: 경로 조회와 속도 읽기는 대역)
    _need_launch()
    import importlib.util

    from launch import LaunchContext
    spec = importlib.util.spec_from_file_location("real_pode_launch", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    mod.horizon_cap = lambda cap, params: "0.1"
    ctx = LaunchContext()
    ctx.launch_configurations.update(
        namespace="pode1", use_sim_time="false", heartbeat_timeout_s="1.5",
        horizon_cap_mps="", battery_topic=battery_topic, battery_type=battery_type,
        params_file="x", dock_aside=dock_aside, follow_wall=follow_wall, loc_trust=loc_trust,
        plan_keep=plan_keep, pose_relay=pose_relay, lean_timers=lean_timers, **given_args)
    if plan_keep is None:  # plan_keep을 선언하지 않은 launch(예: PROBE_LAUNCH)를 흉내 낸다
        ctx.launch_configurations.pop("plan_keep")
    for name, given in (("pose_relay", pose_relay), ("lean_timers", lean_timers)):
        if given is None:
            ctx.launch_configurations.pop(name)
    return mod._fsm(ctx), ctx


def test_launch_declares_dock_aside_default_false():
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch2", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == "dock_aside"]
    assert len(decl) == 1
    assert "".join(t.text for t in decl[0].default_value) == "false"


def test_launch_declares_plan_keep_default_true():
    # 길 유지 노드(해결안 A)는 실물에서 기본 켬(11-26 실물 확인 뒤)
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch3", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == "plan_keep"]
    assert len(decl) == 1
    assert "".join(t.text for t in decl[0].default_value) == "true"


def test_launch_declares_bt_after_plan_keep_default_true():
    # 켜는 순서 고침(G12)은 결함 고침이라 실물에서도 기본 켬. false면 예전 순서
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch4", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == "bt_after_plan_keep"]
    assert len(decl) == 1
    assert "".join(t.text for t in decl[0].default_value) == "true"


# ---- deploy.sh: 복사하는 패키지가 기대는 저장소 패키지도 함께 복사한다 ----
def _deploy_packages():
    text = (KIT / "deploy.sh").read_text(encoding="utf-8")
    m = re.search(r"^packages=\(([^)]*)\)", text, re.M)
    assert m, "packages=(...) not in deploy.sh"
    return m.group(1).split()


def _repo_packages():
    out = subprocess.run(["git", "-C", str(ROOT), "ls-files", "*package.xml"],
                         capture_output=True, text=True, check=True).stdout.split()
    found = {}
    for rel in out:
        name = re.search(r"<name>([^<]+)</name>", (ROOT / rel).read_text("utf-8")).group(1)
        found[name] = str(Path(rel).parent)
    return found


def test_deploy_copies_every_repo_dependency():
    repo = _repo_packages()
    deployed = _deploy_packages()
    assert "pode/pode_plan_keep" in deployed
    for rel in deployed:
        xml = (ROOT / rel / "package.xml").read_text("utf-8")
        for dep in re.findall(r"<(?:exec_depend|depend|build_depend)>([^<]+)<", xml):
            if dep in repo:
                assert repo[dep] in deployed, f"{rel} needs {dep} ({repo[dep]})"


# ---- deploy.sh: 옛 커밋으로 되돌려 배포해도 바뀐 파일은 다시 빌드된다 ----
# git archive는 모든 파일 시각을 커밋 시각으로 찍는다. 그 시각을 그대로 옮기면 더 새 커밋의
# 빌드 결과보다 소스가 오래돼 colcon이 새로 복사 · 컴파일하지 않는다(12-02 pode2에서 겪음)
def _fake_ssh(tmp_path):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    ssh = bin_dir / "ssh"
    ssh.write_text("#!/bin/sh\n"
                   "while [ $# -gt 0 ]; do case $1 in -l|-p|-o|-i|-e) shift 2;; -*) shift;; *) break;; esac; done\n"
                   "shift\nexec sh -c \"$*\"\n")
    ssh.chmod(0o755)
    home = tmp_path / "home"
    home.mkdir()
    env = dict(os.environ, PATH=f"{bin_dir}:{os.environ['PATH']}", HOME=str(home))
    return env, home


@pytest.mark.skipif(shutil.which("rsync") is None, reason="rsync 없음")
def test_deploy_rollback_marks_changed_files_newer(tmp_path):
    env, home = _fake_ssh(tmp_path)
    run = lambda: subprocess.run(["bash", str(KIT / "deploy.sh"), "fakehost"], env=env,
                                 capture_output=True, text=True, check=True)
    run()
    src = home / "nav2fleet_ws" / "src" / "pode" / "pode_fsm"
    changed = src / "pode_fsm" / "node.py"
    same = src / "package.xml"
    assert changed.read_bytes() == (ROOT / "pode/pode_fsm/pode_fsm/node.py").read_bytes()
    commit = int(subprocess.run(["git", "-C", str(ROOT), "log", "-1", "--format=%ct"],
                                capture_output=True, text=True, check=True).stdout)
    while time.time() - commit < 4:
        time.sleep(0.5)
    # 더 새 커밋이 깔려 있던 상태: 내용이 다르고 시각은 HEAD 커밋보다 늦다
    later = commit + (time.time() - commit) / 2
    changed.write_text("# 더 새 커밋의 내용\n")
    os.utime(changed, (later, later))
    os.utime(same, (later, later))
    run()
    assert changed.read_bytes() == (ROOT / "pode/pode_fsm/pode_fsm/node.py").read_bytes()
    assert changed.stat().st_mtime > later
    # 내용이 같은 파일은 건드리지 않아 C++ 패키지를 통째로 다시 빌드하지 않는다
    assert same.stat().st_mtime == pytest.approx(later, abs=1e-3)


# ---- start.sh: PLAN_KEEP 기본 켬, 0이면 launch에 plan_keep:=false ----
def _start_args(tmp_path, extra, make_params="print('params ok')\n"):
    """start.sh는 진짜, 대역 ros2가 받은 인자를 한 줄에 하나씩 적는다."""
    kit = tmp_path / "kit"
    kit.mkdir()
    for name in ("start.sh", "env.sh", "net.sh", "lidar_free.sh"):
        shutil.copy(KIT / name, kit)
    (kit / "make_params.py").write_text(make_params)
    fake = tmp_path / "bin"
    fake.mkdir()
    seen = tmp_path / "ros2.args"
    (fake / "ros2").write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" > "{seen}"\n')
    (fake / "ros2").chmod(0o755)
    env = {"PATH": f"{fake}:/usr/bin:/bin", **_robot_home(tmp_path), **extra}
    run = subprocess.run(["bash", str(kit / "start.sh"), "pode1", "0.12", "0.10", "1.5708"],
                         env=env, capture_output=True, text=True, timeout=30)
    for _ in range(50):
        if seen.exists() and seen.read_text().strip():
            break
        time.sleep(0.1)
    return run, seen.read_text().split("\n") if seen.exists() else None


@pytest.mark.parametrize("extra, want", [({}, "true"), ({"PLAN_KEEP": ""}, "true"),
                                         ({"PLAN_KEEP": "0"}, "false"),
                                         ({"PLAN_KEEP": "1"}, "true")])
def test_start_plan_keep(tmp_path, extra, want):
    # launch 기본이 켬이라 끌 때도 값을 늘 넘긴다
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert args is not None and "namespace:=pode1" in args
    assert [a for a in args if a.startswith("plan_keep:=")] == [f"plan_keep:={want}"]


def test_start_refuses_bad_plan_keep(tmp_path):
    run, args = _start_args(tmp_path, {"PLAN_KEEP": "yes"})
    assert run.returncode == 2
    assert "bad PLAN_KEEP" in run.stdout
    assert args is None


# ---- start.sh: KEEP_TIMED(키퍼 시간 조건) 기본 끔, 1이면 plan_keep_timed:=true ----
@pytest.mark.parametrize("extra, want", [({}, []), ({"KEEP_TIMED": ""}, []),
                                         ({"KEEP_TIMED": "0"}, []),
                                         ({"KEEP_TIMED": "1"}, ["plan_keep_timed:=true"])])
def test_start_keep_timed(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("plan_keep_timed:=")] == want
    assert "plan_keep:=true" in args


@pytest.mark.parametrize("extra, said", [({"KEEP_TIMED": "yes"}, "bad KEEP_TIMED"),
                                         ({"KEEP_TIMED": "1", "PLAN_KEEP": "0"},
                                          "KEEP_TIMED=1 needs PLAN_KEEP")])
def test_start_refuses_a_bad_keep_timed(tmp_path, extra, said):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 2
    assert said in run.stdout
    assert args is None


def test_real_launch_declares_plan_keep_timed_default_false():
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch", KIT / "real_pode.launch.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.get_package_share_directory = lambda name: "/nonexistent/" + name
    [arg] = [a for a in module.generate_launch_description().entities
             if isinstance(a, DeclareLaunchArgument) and a.name == "plan_keep_timed"]
    assert arg.default_value[0].text == "false"


# ---- start.sh: stop.sh가 내린 지 START_REST_S가 안 됐으면 기다렸다 띄운다(12-15 내린 직후 다시 띄우기 실패) ----
def _start_after_stop(tmp_path, ago, extra, stop_during=None):
    """logs/stopped_at을 ago초 전으로 두고 진짜 start.sh를 돌린다. stop_during초 뒤 정지 기록을 덧붙인다."""
    kit = tmp_path / "kit"
    (kit / "logs").mkdir(parents=True)
    for name in ("start.sh", "env.sh", "net.sh", "lidar_free.sh"):
        shutil.copy(KIT / name, kit)
    (kit / "make_params.py").write_text("print('params ok')\n")
    if ago is not None:
        (kit / "logs/stopped_at").write_text(f"{int(time.time()) - ago}\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    seen = tmp_path / "ros2.args"
    (fake / "ros2").write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" > "{seen}"\n')
    (fake / "ros2").chmod(0o755)
    env = {"PATH": f"{fake}:/usr/bin:/bin", **_robot_home(tmp_path), **extra}
    proc = subprocess.Popen(["bash", str(kit / "start.sh"), "pode1", "0.12", "0.10", "1.5708"],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    t0 = time.monotonic()
    if stop_during is not None:
        time.sleep(stop_during)
        with open(kit / "logs/estop.log", "a") as f:
            f.write(f"\n{int(time.time())}\n")
    out, _ = proc.communicate(timeout=30)
    took = time.monotonic() - t0
    for _ in range(50):
        if seen.exists() and seen.read_text().strip():
            break
        time.sleep(0.1)
    return proc.returncode, out, took, seen.exists()


def test_start_waits_out_the_rest_after_a_recent_stop(tmp_path):
    # 기록은 초 단위라 실제로 기다리는 시간은 2 ~ 3 s
    rc, out, took, launched = _start_after_stop(tmp_path, 0, {"START_REST_S": "3"})
    assert rc == 0, out
    assert "waiting" in out
    assert took >= 1.8
    assert launched


@pytest.mark.parametrize("ago, extra", [(None, {}), (100, {}), (0, {"START_REST_S": "0"}),
                                        (-50, {"START_REST_S": "3"})])
def test_start_does_not_wait(tmp_path, ago, extra):
    # 기록 없음 · 오래전 · 끔 · 시계가 거꾸로 간 기록은 기다리지 않는다
    rc, out, took, launched = _start_after_stop(tmp_path, ago, extra)
    assert rc == 0, out
    assert "waiting" not in out
    assert launched


def test_start_gives_up_when_a_stop_is_recorded_while_waiting(tmp_path):
    rc, out, took, launched = _start_after_stop(tmp_path, 0, {"START_REST_S": "20"}, stop_during=1.0)
    assert rc == 3, out
    assert "not started" in out
    assert took < 10
    assert not launched


def test_start_refuses_bad_rest(tmp_path):
    rc, out, _, launched = _start_after_stop(tmp_path, None, {"START_REST_S": "1.5"})
    assert rc == 2
    assert "bad START_REST_S" in out
    assert not launched


def test_launch_default_does_not_wrap_fsm():
    _need_launch()
    from launch.actions import GroupAction, IncludeLaunchDescription
    acts, _ = _fsm_actions("false")
    assert any(isinstance(a, IncludeLaunchDescription) for a in acts)
    assert not any(isinstance(a, GroupAction) for a in acts)


def _declared_default(name):
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch3", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == name]
    assert len(decl) == 1
    return "".join(t.text for t in decl[0].default_value)


def test_launch_reads_the_pinky_battery_topic_by_default():
    # 핑키 프로 battery_publisher: /<ns>/battery/percent(Float32, 0~100). 이름공간은 pode_fsm이 붙인다
    assert _declared_default("battery_topic") == "battery/percent"
    assert _declared_default("battery_type") == "Float32"


def test_launch_hands_the_battery_topic_and_type_to_pode_fsm():
    _need_launch()
    from launch.actions import IncludeLaunchDescription
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    acts, ctx = _fsm_actions("false", battery_topic="battery/percent", battery_type="Float32")
    include = next(a for a in acts if isinstance(a, IncludeLaunchDescription))
    given = {k: perform_substitutions(ctx, normalize_to_list_of_substitutions(v))
             for k, v in include.launch_arguments}
    assert (given["battery_topic"], given["battery_type"]) == ("battery/percent", "Float32")


def test_launch_dock_aside_wraps_fsm_with_remap():
    _need_launch()
    from launch.actions import GroupAction, IncludeLaunchDescription
    from launch.utilities import perform_substitutions
    from launch_ros.actions import SetRemap
    acts, ctx = _fsm_actions("true")
    group = next(a for a in acts if isinstance(a, GroupAction))
    inner = group.get_sub_entities()
    remap = next(a for a in inner if isinstance(a, SetRemap))
    assert perform_substitutions(ctx, remap.src) == "/pode1/dock"
    assert perform_substitutions(ctx, remap.dst) == "/pode1/dock_fsm"
    assert any(isinstance(a, IncludeLaunchDescription) for a in inner)


# ---- 실제 pode_fsm으로 확인: remap이 Dock 서버 이름에 닿는가 ----
PROBE_LAUNCH = """import importlib.util
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
spec = importlib.util.spec_from_file_location("rp", {path!r})
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def generate_launch_description():
    d = {{"namespace": "pode1", "use_sim_time": "false", "heartbeat_timeout_s": "0",
         "horizon_cap_mps": "0.1", "battery_topic": "", "battery_type": "BatteryState",
         "params_file": {params!r},
         "dock_aside": "false", "through_controller_id": "FollowPathThrough",
         "follow_wall": "false", "loc_trust": "true"}}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in d.items()]
                             + [OpaqueFunction(function=mod._fsm)])
"""


def _action_servers(env, name):
    run = subprocess.run(["ros2", "action", "info", name], capture_output=True, text=True,
                         env=env, timeout=30)
    assert run.returncode == 0, f"ros2 action info {name} failed: {run.stderr}"
    assert "Action servers:" in run.stdout, f"unexpected output: {run.stdout!r}"
    text = run.stdout.split("Action servers:")[-1]
    return [t.strip() for t in text.splitlines()[1:] if t.strip()]


def _group_alive(pgid):
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except OSError:
        return True
    return True


def _stop_group(proc):
    # 그룹 전체가 없어질 때까지 INT -> TERM -> KILL로 올린다.
    # 정리 오류가 시험 결과를 가리지 않게 한다
    import signal
    pgid = proc.pid
    for sig, wait in ((signal.SIGINT, 15), (signal.SIGTERM, 10), (signal.SIGKILL, 10)):
        try:
            os.killpg(pgid, sig)
        except OSError:
            pass
        end = time.time() + wait
        while time.time() < end:
            if proc.poll() is not None:
                proc.wait()  # 리더 좀비를 거둔다
            if not _group_alive(pgid):
                return
            time.sleep(0.1)
    import warnings
    warnings.warn(f"process group {pgid} still alive after SIGKILL")  # noqa: B028


@pytest.mark.parametrize("aside,present,absent", [("true", "dock_fsm", "dock"),
                                                  ("false", "dock", "dock_fsm")])
def test_launch_dock_aside_moves_real_fsm_server(tmp_path, aside, present, absent):
    _need_launch()
    if shutil.which("ros2") is None:
        pytest.skip("ros2 not available")
    if subprocess.run(["ros2", "pkg", "prefix", "pode_fsm"], capture_output=True).returncode:
        pytest.skip("pode_fsm not installed")
    # 호출한 쪽이 도메인을 정한다(6, 12, 50~59는 쓰지 않는다)
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    if (not domain.isdigit() or int(domain) in (6, 12) or 50 <= int(domain) <= 59
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
        pytest.skip("set ROS_DOMAIN_ID (not 6, 12, 50-59) and "
                    "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
    env = dict(os.environ)
    # 같은 도메인에 이미 서버가 있으면 결과를 믿을 수 없다
    for name in ("/pode1/dock", "/pode1/dock_fsm"):
        if _action_servers(env, name):
            pytest.skip(f"a server already exists on {name} in this domain")
    import make_params
    make_params.write_params(0.12, tmp_path / "params")
    (tmp_path / "probe.launch.py").write_text(PROBE_LAUNCH.format(
        path=str(KIT / "real_pode.launch.py"),
        params=str(tmp_path / "params" / "nav2_params.yaml")))
    launch = subprocess.Popen(["ros2", "launch", str(tmp_path / "probe.launch.py"),
                               f"dock_aside:={aside}"], env=env, start_new_session=True,
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        want, other = f"/pode1/{present}", f"/pode1/{absent}"
        servers = []
        for _ in range(20):
            servers = _action_servers(env, want)
            if servers:
                break
            time.sleep(0.5)
        assert servers == ["/pode1/pode_fsm"]
        assert _action_servers(env, other) == []
    finally:
        _stop_group(launch)


def test_launch_keeps_shutdown():
    text = (KIT / "real_pode.launch.py").read_text(encoding="utf-8")
    assert "OnProcessExit" in text and "Shutdown(" in text
    assert "cmd_watchdog.py" in text
    assert "bringup_robot.launch.xml" in text
    for name in LAUNCH_MAPS:
        assert f"{name}.yaml" in text
    assert 'MAPS / "arena_v7.yaml"' not in text  # 5 cm 지도는 기본이 아니다


def test_amcl_reads_the_drawing_fine_map():
    text = (KIT / "real_pode.launch.py").read_text(encoding="utf-8")
    line = next(t for t in text.splitlines() if '"map_fine"' in t and "DeclareLaunchArgument" in t)
    assert f'MAPS / "{AMCL_MAP}.yaml"' in line


def test_old_slam_map_file_is_kept():
    # 되돌릴 때 쓰도록 남긴다(map_fine:=.../arena_real_slam.yaml)
    from PIL import Image
    meta = _load(KIT / "maps" / f"{OLD_SLAM_MAP}.yaml")
    assert meta["image"] == f"{OLD_SLAM_MAP}.pgm" and meta["mode"] == "trinary"
    assert meta["resolution"] == 0.005 and meta["origin"] == [-0.1, -0.1, 0.0]
    # 205(미지)는 미지로 남아야 한다
    p_unknown = (255 - 205) / 255.0
    assert meta["free_thresh"] < p_unknown < meta["occupied_thresh"]
    img = Image.open(KIT / "maps" / meta["image"])
    assert img.size == (440, 240)
    px = img.load()

    def cell(x, y):  # 경기장 좌표 -> 픽셀 값
        return px[int((x + 0.1) / 0.005), 239 - int((y + 0.1) / 0.005)]
    # 네 벽은 직선: 안쪽 면 x 0.01 / 1.965, y 0.01 / 0.965
    for i in range(79):
        x = 0.0125 + i * 0.025
        assert cell(x, 0.0075) == 0 and cell(x, 0.9675) == 0
        assert cell(x, -0.0125) == 0 and cell(x, 0.9875) == 0
    for i in range(39):
        y = 0.0125 + i * 0.025
        assert cell(0.0075, y) == 0 and cell(1.9675, y) == 0
        assert cell(-0.0125, y) == 0 and cell(1.9875, y) == 0
    # 급행 통로 가운데와 남쪽 통로는 빈칸, 진열대 B 는 점유
    assert cell(1.0, 0.89) == 254 and cell(1.0, 0.2) == 254
    assert cell(0.83, 0.37) == 0  # 진열대 B 남쪽 면 (속은 미지)


# 옛 진열대 끝으로 그린 채 둘 키트 그림. 키트 지도를 다시 만들면 비운다
KIT_PENDING_TAPE_2026_11_23 = set()
OLD_SHELF_ENDS = (("  - [0.654, 0.754, 1.574, 0.794]", "  - [0.634, 0.754, 1.574, 0.794]"),
                  ("  - [0.704, 0.364, 1.014, 0.404]", "  - [0.684, 0.364, 1.014, 0.404]"))


def test_kit_maps_are_drawn_from_the_real_shelves(tmp_path):
    # 키트 지도 = python3 -m fleet_gz_sim.arena --layout v7 --real 의 결과(실측 진열대)
    pytest.importorskip("fleet_core")
    arena = pytest.importorskip("fleet_gz_sim.arena")
    from fleet_core.fleet_map import load_fleet_map
    from fleet_core.fleet_map.fleet_map import fleet_map_from_text
    arena.main(["--layout", "v7", "--real", "--out", str(tmp_path / "now")])
    old = load_fleet_map("v7").source_text
    for new, before in OLD_SHELF_ENDS:
        assert new in old, new  # --real은 shelves만 본다(sim_shelves 같은 줄도 함께 바뀐다)
        old = old.replace(new, before)
    before = fleet_map_from_text(old)
    arena.generate(tmp_path / "old", before, real=True)
    arena.generate_nav_variants(tmp_path / "old", before, real=True)
    for name in ("arena_v7", *MAPS, "arena_v7_a1"):
        for ext in (".yaml", ".pgm"):
            made = "old" if name + ext in KIT_PENDING_TAPE_2026_11_23 else "now"
            kit = KIT / "maps" / (name + ext)
            assert kit.read_bytes() == (tmp_path / made / "maps" / (name + ext)).read_bytes(), name
    # 대기 그림은 지금 진열대로 그린 것과 정말 다르다(같아지면 목록을 비운다)
    for name in KIT_PENDING_TAPE_2026_11_23:
        assert (KIT / "maps" / name).read_bytes() != (tmp_path / "now" / "maps" / name).read_bytes(), name


def test_kit_map_images_are_the_pinned_measured_maps():
    # 위 생성 비교는 fleet_gz_sim이 없으면 건너뛴다. 이 시험은 늘 돈다
    import hashlib
    names = sorted(path.name for path in (KIT / "maps").glob("*.pgm"))
    assert names == sorted(KIT_MAP_SHA256), "새 키트 지도는 KIT_MAP_SHA256에도 적는다"
    for name, digest in KIT_MAP_SHA256.items():
        assert hashlib.sha256((KIT / "maps" / name).read_bytes()).hexdigest() == digest, name


def test_kit_and_sim_maps_draw_shelf_a_north_face_at_the_measured_height():
    # 키트와 시뮬 1 cm 지도 모두 진열대 A 북쪽 면이 0.794다(x 1.0)
    from PIL import Image

    def cell(path, x, y):
        meta = _load(path)
        img = Image.open(path.parent / meta["image"])
        ox, oy = meta["origin"][:2]
        res = meta["resolution"]
        return img.getpixel((int((x - ox) / res), img.height - 1 - int((y - oy) / res)))
    for path in (KIT / "maps" / "arena_v7_fine.yaml",
                 ROOT / "sim" / "fleet_gz_sim" / "maps" / "arena_v7_fine.yaml"):
        assert cell(path, 1.0, 0.792) == 0 and cell(path, 1.0, 0.805) == 254, path


# ---- cmd_watchdog.py ----
def test_watchdog_rule_without_ros():
    import cmd_watchdog
    assert cmd_watchdog.WATCHDOG_S == pytest.approx(0.4)
    assert not cmd_watchdog.overdue(None, 100.0)
    assert not cmd_watchdog.overdue(100.0, 100.3)
    assert cmd_watchdog.overdue(100.0, 100.5)


# ---- 셸 스크립트 ----
SCRIPTS = ("start.sh", "stop.sh", "env.sh", "deploy.sh", "net.sh", "pc_env.sh",
           "discovery_server.sh")


@pytest.mark.parametrize("name", SCRIPTS)
def test_scripts_parse(name):
    assert subprocess.run(["bash", "-n", str(KIT / name)]).returncode == 0


def test_env_values():
    text = (KIT / "env.sh").read_text(encoding="utf-8")
    assert "net.sh" in text
    for path in ("/opt/ros/jazzy/setup.bash", "pinky_pro/install/local_setup.bash",
                 "nav2fleet_ws/install/local_setup.bash"):
        assert path in text
    # 도메인은 net.sh 한곳에만 둔다
    assert "export ROS_DOMAIN_ID=6" in (KIT / "net.sh").read_text(encoding="utf-8")
    assert "ROS_DOMAIN_ID" not in text


# ---- 통신 설정: net.sh(로봇과 PC 공통), env.sh, pc_env.sh, discovery_server.sh ----
NET_VARS = ("ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_AUTOMATIC_DISCOVERY_RANGE",
            "ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS")
DEFAULT_SERVER = "192.168.2.252:11811"
# 다른 설정이 남아 있는 셸에서 시작한다
POLLUTED = {"ROS_DOMAIN_ID": "12", "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST", "ROS_DISCOVERY_SERVER": "10.9.9.9:1",
            "ROS_SUPER_CLIENT": "TRUE", "ROS_LOCALHOST_ONLY": "1", "ROS_STATIC_PEERS": "10.9.9.8"}
SERVER_MODE = {"ROS_DOMAIN_ID": "6", "RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
               "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET", "ROS_DISCOVERY_SERVER": DEFAULT_SERVER}
MULTICAST_MODE = {k: v for k, v in SERVER_MODE.items() if k != "ROS_DISCOVERY_SERVER"}
PRINT_NET = ('for v in ' + " ".join(NET_VARS)
             + '; do [ -z "${!v+x}" ] || echo "$v=${!v}"; done')


def _net_values(text):
    out = {}
    for line in text.splitlines():
        key, sep, value = line.partition("=")
        if sep and key in NET_VARS:
            out[key] = value
    return out


def _sourced(lines, extra=None, cwd=None):
    """다른 값이 남은 bash에서 줄들을 돌리고, 끝난 뒤의 통신 변수를 읽는다."""
    env = {"PATH": "/usr/bin:/bin", "HOME": "/nonexistent", **POLLUTED, **(extra or {})}
    run = subprocess.run(["bash", "-c", "\n".join(lines + [PRINT_NET])], env=env, cwd=cwd,
                         capture_output=True, text=True, timeout=30)
    return run, _net_values(run.stdout)


def test_net_default_is_server_mode_and_clears_old_values():
    run, got = _sourced([f'source "{KIT}/net.sh"'])
    assert run.returncode == 0, run.stderr
    assert got == SERVER_MODE


def test_net_other_server_address():
    run, got = _sourced([f'DISCOVERY_SERVER=10.0.0.5:12000 source "{KIT}/net.sh"'])
    assert got == {**SERVER_MODE, "ROS_DISCOVERY_SERVER": "10.0.0.5:12000"}


@pytest.mark.parametrize("extra", [{}, {"SUPER": "1"}])
def test_net_off_is_multicast_and_ignores_super(extra):
    run, got = _sourced([f'source "{KIT}/net.sh"'], {"DISCOVERY_SERVER": "off", **extra})
    assert run.returncode == 0, run.stderr
    assert got == MULTICAST_MODE


def test_net_super_client():
    run, got = _sourced([f'SUPER=1 source "{KIT}/net.sh"'])
    assert got == {**SERVER_MODE, "ROS_SUPER_CLIENT": "TRUE"}


def test_net_resourcing_super_normal_off_in_one_shell():
    run, got = _sourced([
        f'SUPER=1 source "{KIT}/net.sh"', 'echo "A $ROS_SUPER_CLIENT"',
        f'source "{KIT}/net.sh"', 'echo "B ${ROS_SUPER_CLIENT:-none} $ROS_DISCOVERY_SERVER"',
        f'DISCOVERY_SERVER=off source "{KIT}/net.sh"',
        'echo "C ${ROS_DISCOVERY_SERVER:-none} ${ROS_SUPER_CLIENT:-none}"',
        # 앞에 붙인 값은 셸에 남지 않는다
        'echo "D ${SUPER:-unset} ${DISCOVERY_SERVER:-unset}"'])
    out = run.stdout.splitlines()
    assert "A TRUE" in out
    assert f"B none {DEFAULT_SERVER}" in out
    assert "C none none" in out
    assert "D unset unset" in out
    assert got == MULTICAST_MODE


@pytest.mark.parametrize("nounset", [True, False])
def test_net_works_under_caller_nounset(nounset):
    run, got = _sourced((["set -u"] if nounset else []) + [f'source "{KIT}/net.sh"'])
    assert run.returncode == 0, run.stderr
    assert got == SERVER_MODE


def _robot_home(tmp_path):
    """로봇의 ~/pinky_pro, ~/nav2fleet_ws setup과 ROS setup 대역."""
    home = tmp_path / "home"
    for rel in ("pinky_pro/install/local_setup.bash", "nav2fleet_ws/install/local_setup.bash"):
        path = home / rel
        path.parent.mkdir(parents=True)
        path.write_text("")
    ros = tmp_path / "ros_setup.bash"
    ros.write_text("export ROS_STUB=1\n")
    return {"HOME": str(home), "ROS_SETUP": str(ros)}


def test_env_reads_net_next_to_itself(tmp_path):
    # 다른 폴더에서 source해도 옆의 net.sh를 읽는다(launch 설명의 사용법)
    run, got = _sourced([f'source "{KIT}/env.sh"'], _robot_home(tmp_path), cwd=tmp_path)
    assert run.returncode == 0, run.stdout + run.stderr
    assert got == SERVER_MODE


def _start_with_real_env(tmp_path, extra):
    """start.sh, env.sh, net.sh는 진짜. 대역 ros2가 받은 통신 변수를 적는다."""
    kit = tmp_path / "kit"
    kit.mkdir()
    for name in ("start.sh", "env.sh", "net.sh", "lidar_free.sh"):
        shutil.copy(KIT / name, kit)
    (kit / "make_params.py").write_text("print('params ok')\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    seen = tmp_path / "ros2.env"
    (fake / "ros2").write_text(f'#!/bin/bash\n{PRINT_NET} > "{seen}"\n')
    (fake / "ros2").chmod(0o755)
    env = {"PATH": f"{fake}:/usr/bin:/bin", **POLLUTED, **_robot_home(tmp_path), **extra}
    run = subprocess.run(["bash", str(kit / "start.sh"), "pode1", "0.12", "0.10", "1.5708"],
                         env=env, capture_output=True, text=True, timeout=30)
    for _ in range(50):
        if seen.exists() and seen.read_text().strip():
            break
        time.sleep(0.1)
    return run, _net_values(seen.read_text() if seen.exists() else "")


def test_start_launch_gets_server_mode(tmp_path):
    run, got = _start_with_real_env(tmp_path, {})
    assert run.returncode == 0, run.stdout + run.stderr
    assert got == SERVER_MODE


def test_start_launch_gets_multicast_when_off(tmp_path):
    run, got = _start_with_real_env(tmp_path, {"DISCOVERY_SERVER": "off"})
    assert run.returncode == 0, run.stdout + run.stderr
    assert got == MULTICAST_MODE


def _pc_setups(tmp_path, workspace=True):
    """PC의 ROS setup과 작업공간 setup 대역. 진짜 setup처럼 정의되지 않은 변수를 읽는다."""
    ros = tmp_path / "ros_setup.bash"
    ros.write_text(': "${UNDEFINED_IN_TEST}"\nexport ROS_STUB=1\n')
    ws = tmp_path / "ws_setup.bash"
    if workspace:
        # setup이 셸 옵션을 바꿔도 pc_env.sh가 원래대로 돌린다
        ws.write_text('export STUB_MARK=overlay\nset -u\n')
    return {"ROS_SETUP": str(ros), "NAV2FLEET_WS_SETUP": str(ws)}


@pytest.mark.parametrize("nounset", [True, False])
def test_pc_env_reads_setups_and_keeps_caller_nounset(tmp_path, nounset):
    run, got = _sourced((["set -u"] if nounset else []) + [
        f'source "{KIT}/pc_env.sh"', 'echo "MARK=${STUB_MARK:-none}"',
        'case $- in *u*) echo NOUNSET_ON ;; *) echo NOUNSET_OFF ;; esac'], _pc_setups(tmp_path))
    assert run.returncode == 0, run.stderr
    assert "MARK=overlay" in run.stdout
    assert ("NOUNSET_ON" if nounset else "NOUNSET_OFF") in run.stdout
    assert got == SERVER_MODE


def test_pc_env_super_and_off(tmp_path):
    setups = _pc_setups(tmp_path)
    run, got = _sourced([f'SUPER=1 source "{KIT}/pc_env.sh"'], setups)
    assert got == {**SERVER_MODE, "ROS_SUPER_CLIENT": "TRUE"}
    run, got = _sourced([f'SUPER=1 DISCOVERY_SERVER=off source "{KIT}/pc_env.sh"'], setups)
    assert got == MULTICAST_MODE


def test_pc_env_missing_workspace_warns_and_still_sets(tmp_path):
    setups = _pc_setups(tmp_path, workspace=False)
    run, got = _sourced([f'source "{KIT}/pc_env.sh"', 'echo "RC=$?"'], setups)
    assert "RC=0" in run.stdout
    assert setups["NAV2FLEET_WS_SETUP"] in run.stderr
    assert got == SERVER_MODE


NOUNSET_STATE = 'case $- in *u*) echo NOUNSET_ON ;; *) echo NOUNSET_OFF ;; esac'


@pytest.mark.parametrize("nounset", [True, False])
def test_pc_env_missing_ros_returns_without_closing_the_shell(tmp_path, nounset):
    run, got = _sourced((["set -u"] if nounset else []) + [
        f'source "{KIT}/pc_env.sh"', 'echo "RC=$?"', NOUNSET_STATE,
        'compgen -v _pc_ || echo NO_HELPERS'], {"ROS_SETUP": str(tmp_path / "nope.bash")})
    assert "RC=1" in run.stdout
    assert ("NOUNSET_ON" if nounset else "NOUNSET_OFF") in run.stdout
    assert "NO_HELPERS" in run.stdout
    assert str(tmp_path / "nope.bash") in run.stderr


@pytest.mark.parametrize("broken", ["ros", "workspace"])
@pytest.mark.parametrize("nounset", [True, False])
def test_pc_env_failing_setup_returns_1(tmp_path, broken, nounset):
    # setup 파일은 있는데 실패하면 성공처럼 넘어가지 않는다
    setups = _pc_setups(tmp_path)
    # 실패하면서 nounset까지 켜는 setup
    Path(setups["ROS_SETUP" if broken == "ros" else "NAV2FLEET_WS_SETUP"]).write_text(
        "set -u\nreturn 3\n")
    run, got = _sourced((["set -u"] if nounset else []) + [
        f'source "{KIT}/pc_env.sh"', 'echo "RC=$?"', NOUNSET_STATE,
        'compgen -v _pc_ || echo NO_HELPERS'], setups)
    assert "RC=1" in run.stdout
    assert ("NOUNSET_ON" if nounset else "NOUNSET_OFF") in run.stdout
    assert "NO_HELPERS" in run.stdout
    assert "pc_env.sh" in run.stderr


@pytest.mark.parametrize("net", [None, "set -u\nreturn 2\n"])
@pytest.mark.parametrize("nounset", [True, False])
def test_pc_env_net_failure_returns_1(tmp_path, net, nounset):
    # net.sh가 없거나, 있는데 실패하는 경우
    kit = tmp_path / "kit"
    kit.mkdir()
    shutil.copy(KIT / "pc_env.sh", kit)
    if net is not None:
        (kit / "net.sh").write_text(net)
    setups = _pc_setups(tmp_path)
    # 작업공간 대역은 nounset을 건드리지 않게 해, net.sh가 켠 것만 남는지 본다
    Path(setups["NAV2FLEET_WS_SETUP"]).write_text("export STUB_MARK=overlay\n")
    run, got = _sourced((["set -u"] if nounset else []) + [
        f'source "{kit}/pc_env.sh"', 'echo "RC=$?"', NOUNSET_STATE,
        'compgen -v _pc_ || echo NO_HELPERS'], setups)
    assert "RC=1" in run.stdout
    assert ("NOUNSET_ON" if nounset else "NOUNSET_OFF") in run.stdout
    assert "NO_HELPERS" in run.stdout
    assert "net.sh" in run.stderr


def test_pc_env_leaves_no_helper_variables(tmp_path):
    run, got = _sourced([f'source "{KIT}/pc_env.sh"', 'compgen -v _pc_ || echo NONE'],
                        _pc_setups(tmp_path))
    assert run.stdout.splitlines()[0] == "NONE"


def test_discovery_server_runs_fastdds_in_front(tmp_path):
    fake = tmp_path / "bin"
    fake.mkdir()
    seen = tmp_path / "fastdds.args"
    # 대역 fastdds: 자기 PID, 서버 변수, 인자를 적는다
    (fake / "fastdds").write_text(
        '#!/bin/bash\n{ echo "PID=$$"; echo "DS=${ROS_DISCOVERY_SERVER-unset}"; '
        'echo "SUPER=${ROS_SUPER_CLIENT-unset}"; printf "%s\\n" "$@"; } > "' + str(seen) + '"\n')
    (fake / "fastdds").chmod(0o755)
    ros = tmp_path / "ros_setup.bash"
    # 진짜 setup처럼 정의되지 않은 변수를 읽고, 서버 변수를 export해도 서버에는 가지 않는다
    ros.write_text(': "${UNDEFINED_IN_TEST}"\nexport ROS_DISCOVERY_SERVER=10.9.9.7:1\n')
    env = {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path), "ROS_SETUP": str(ros),
           "ROS_DISCOVERY_SERVER": "10.9.9.9:1", "ROS_SUPER_CLIENT": "TRUE"}
    proc = subprocess.Popen(["bash", str(KIT / "discovery_server.sh")], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    out, err = proc.communicate(timeout=10)
    assert proc.returncode == 0, err
    lines = seen.read_text().splitlines()
    # exec: 스크립트 프로세스가 그대로 fastdds가 된다(터미널의 Ctrl+C가 바로 간다)
    assert lines[0] == f"PID={proc.pid}"
    assert lines[1:3] == ["DS=unset", "SUPER=unset"]
    # 포트는 net.sh 기본 주소의 포트와 같다
    port = DEFAULT_SERVER.split(":")[1]
    assert lines[3:] == ["discovery", "-i", "0", "-p", port]


def test_discovery_server_without_ros(tmp_path):
    env = {"PATH": "/usr/bin:/bin", "HOME": str(tmp_path), "ROS_SETUP": str(tmp_path / "nope")}
    run = subprocess.run(["bash", str(KIT / "discovery_server.sh")], env=env,
                         capture_output=True, text=True, timeout=10)
    assert run.returncode == 1


def test_start_usage_and_speed_refusal():
    run = subprocess.run(["bash", str(KIT / "start.sh"), "pode1", "0.1"],
                         capture_output=True, text=True)
    assert run.returncode == 2
    before = sorted(p.name for p in KIT.iterdir() if p.name != "logs")
    run = subprocess.run(["bash", str(KIT / "start.sh"), "pode1", "0.12", "0.10", "1.5708",
                          "0.3"], capture_output=True, text=True)
    assert run.returncode != 0
    # 잠금 파일(logs/) 말고는 아무것도 만들지 않았다
    assert sorted(p.name for p in KIT.iterdir() if p.name != "logs") == before
    assert not (KIT / "logs" / "launch.pid").exists()


def _stub_kit(tmp_path):
    # start.sh만 진짜, make_params와 env는 대역(env에서 멈춰 launch까지 가지 않는다)
    shutil.copy(KIT / "start.sh", tmp_path)
    shutil.copy(KIT / "lidar_free.sh", tmp_path)
    (tmp_path / "make_params.py").write_text(
        "import sys\nprint('params ok', *sys.argv[1:])\n")
    (tmp_path / "env.sh").write_text("echo ENV_REACHED\nreturn 1\n")
    return tmp_path / "start.sh"


def test_start_refuses_while_another_start_holds_the_lock(tmp_path):
    import fcntl
    start = _stub_kit(tmp_path)
    (tmp_path / "logs").mkdir()
    with open(tmp_path / "logs" / "start.lock", "w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        run = subprocess.run(["bash", str(start), "pode1", "0.12", "0.10", "1.5708"],
                             capture_output=True, text=True, timeout=10)
    assert run.returncode == 1
    assert "another start.sh" in run.stdout and "ENV_REACHED" not in run.stdout
    assert "params ok" not in run.stdout  # 잠금보다 먼저 사본을 바꾸지 않는다
    # 잠금이 풀리면 env까지 간다(대역 env가 거기서 멈춘다)
    run = subprocess.run(["bash", str(start), "pode1", "0.12", "0.10", "1.5708"],
                         capture_output=True, text=True, timeout=10)
    assert run.returncode == 1 and "ENV_REACHED" in run.stdout


def _start_with_fake_ros2(tmp_path, peer_robots, dock_stub=None, fixed_line=None):
    # 대역 ros2가 받은 인자를 파일에 적고 끝난다. PEER_ROBOTS=None이면 변수를 빼고 돌린다
    start = _stub_kit(tmp_path)
    (tmp_path / "env.sh").write_text("return 0\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "ros2").write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" > "{tmp_path}/ros2.args"\n')
    (fake / "ros2").chmod(0o755)
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}")
    env.pop("PEER_ROBOTS", None)
    if peer_robots is not None:
        env["PEER_ROBOTS"] = peer_robots
    env.pop("DOCK_STUB", None)
    if dock_stub is not None:
        env["DOCK_STUB"] = dock_stub
    env.pop("FIXED_LINE_CHECK", None)
    if fixed_line is not None:
        env["FIXED_LINE_CHECK"] = fixed_line
    run = subprocess.run(["bash", str(start), "pode1", "0.12", "0.10", "1.5708"],
                         capture_output=True, text=True, env=env, timeout=30)
    args = tmp_path / "ros2.args"
    for _ in range(50):
        if args.exists() and args.read_text().strip():
            break
        time.sleep(0.1)
    return run, (args.read_text().splitlines() if args.exists() else [])


# 예전 start.sh가 ros2에 넘기던 인자 그대로
OLD_ARGV = ["launch", "./real_pode.launch.py", "namespace:=pode1", "initial_x:=0.12",
            "initial_y:=0.10", "initial_yaw:=1.5708"]
# 길 유지는 기본 켬이라 start.sh가 늘 끝에 넘긴다
KEEP = ["plan_keep:=true"]


@pytest.mark.parametrize("value", ["pode1,pode2", "pode2,pode3", "pode_a"])
def test_start_peer_robots_adds_peer_arguments(tmp_path, value):
    run, argv = _start_with_fake_ros2(tmp_path, value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == OLD_ARGV + ["peer_obstacles:=true", f"peer_robots:={value}"] + KEEP


@pytest.mark.parametrize("value", [None, ""])
def test_start_without_peer_robots_has_no_peer_arguments(tmp_path, value):
    run, argv = _start_with_fake_ros2(tmp_path, value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == OLD_ARGV + KEEP


@pytest.mark.parametrize("value", ["pode1;rm", "pode1,,pode2", "Pode1", "pode1,", ",pode1", "a b",
                                   "2robot", "pode1,3x"])
def test_start_refuses_bad_peer_robots_before_make_params(tmp_path, value):
    run, argv = _start_with_fake_ros2(tmp_path, value)
    assert run.returncode == 2
    assert "PEER_ROBOTS" in run.stdout + run.stderr
    assert "params ok" not in run.stdout and argv == []


# ---- DOCK_STUB ----
def test_start_dock_stub_adds_dock_aside(tmp_path):
    run, argv = _start_with_fake_ros2(tmp_path, None, "1")
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == OLD_ARGV + ["dock_aside:=true"] + KEEP


def test_start_dock_stub_with_peers_order(tmp_path):
    run, argv = _start_with_fake_ros2(tmp_path, "pode1,pode2", "1")
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == OLD_ARGV + ["peer_obstacles:=true", "peer_robots:=pode1,pode2",
                               "dock_aside:=true"] + KEEP


@pytest.mark.parametrize("value", [None, "", "0"])
def test_start_dock_stub_off_keeps_old_argv(tmp_path, value):
    run, argv = _start_with_fake_ros2(tmp_path, None, value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == OLD_ARGV + KEEP


@pytest.mark.parametrize("value", ["yes", "true", "2", "1;rm", " 1"])
def test_start_refuses_bad_dock_stub(tmp_path, value):
    run, argv = _start_with_fake_ros2(tmp_path, None, value)
    assert run.returncode == 2
    assert "DOCK_STUB" in run.stdout + run.stderr
    assert "params ok" not in run.stdout and argv == []


# ---- FIXED_LINE_CHECK ----
@pytest.mark.parametrize("value,flag", [(None, False), ("", False), ("0", False), ("1", True)])
def test_start_fixed_line_check_passes_flag(tmp_path, value, flag):
    run, argv = _start_with_fake_ros2(tmp_path, None, None, value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert ("--fixed-line-check" in run.stdout) is flag
    assert argv == OLD_ARGV + KEEP  # launch 인자는 그대로


@pytest.mark.parametrize("value", ["yes", "true", "2", "1;rm", " 1"])
def test_start_refuses_bad_fixed_line_check(tmp_path, value):
    run, argv = _start_with_fake_ros2(tmp_path, None, None, value)
    assert run.returncode == 2
    assert "FIXED_LINE_CHECK" in run.stdout + run.stderr
    assert "params ok" not in run.stdout and argv == []


# 대역 setsid들: launch.pid를 쓰지 않고 잠만 잔다(ros2까지 가지 않는다)
SLEEPER = '#!/bin/bash\necho $$ > "{d}/fake.pid"\nexec sleep 30\n'
# 진짜 setsid로 새 그룹을 만들고 그룹에 프로세스 둘을 둔다
GROUP = ('#!/bin/bash\nexec /usr/bin/setsid bash -c \'echo $$ > "{d}/fake.pid"; '
         'sleep 30 & echo $! > "{d}/fake2.pid"; exec sleep 30\'\n')
# 새 그룹에서 TERM을 무시한다
DEAF = ('#!/bin/bash\nexec /usr/bin/setsid bash -c \'trap "" TERM; echo $$ > "{d}/fake.pid"; '
        'exec sleep 30\'\n')


def _start_with_fake_setsid(tmp_path, script):
    start = _stub_kit(tmp_path)
    (tmp_path / "env.sh").write_text("return 0\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "setsid").write_text(script.format(d=tmp_path))
    (fake / "setsid").chmod(0o755)
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}")
    return subprocess.run(["bash", str(start), "pode1", "0.12", "0.10", "1.5708"],
                          capture_output=True, text=True, env=env, timeout=30)


def _fake_pids(tmp_path):
    return [int(f.read_text()) for f in (tmp_path / "fake.pid", tmp_path / "fake2.pid")
            if f.exists() and f.read_text().strip()]


def _gone(pids, wait_s=2.0):
    end = time.monotonic() + wait_s
    while time.monotonic() < end and any(_alive(p) for p in pids):
        time.sleep(0.1)
    return not any(_alive(p) for p in pids)


def _kill_all(pids):
    # 살아 있는 것만 죽이고, 그사이 사라지면 넘어간다(죽은 번호를 다른 프로세스가 받았을 수 있다)
    for pid in pids:
        if not _alive(pid):
            continue
        try:
            os.kill(pid, 9)
        except ProcessLookupError:
            pass


@pytest.mark.parametrize("script", [SLEEPER, GROUP], ids=["child_only", "own_group"])
def test_start_stops_a_launch_whose_pid_file_never_appears(tmp_path, script):
    try:
        run = _start_with_fake_setsid(tmp_path, script)
        pids = _fake_pids(tmp_path)
        assert pids
        if script is GROUP:
            assert len(pids) == 2
        assert run.returncode == 1
        assert "stopped it" in run.stdout, run.stdout
        assert _gone(pids, 0.5)  # start.sh가 끝날 때 이미 없다
    finally:
        _kill_all(_fake_pids(tmp_path))


def test_start_says_so_when_the_launch_ignores_term(tmp_path):
    try:
        run = _start_with_fake_setsid(tmp_path, DEAF)
        assert run.returncode == 1
        assert "still running" in run.stdout and "stopped it" not in run.stdout, run.stdout
        pids = _fake_pids(tmp_path)
        assert pids
        assert all(_alive(p) for p in pids)  # KILL로 올리지 않는다
    finally:
        _kill_all(_fake_pids(tmp_path))


def _own_group(tmp_path, *argv):
    proc = subprocess.Popen(list(argv), start_new_session=True, cwd=tmp_path)
    (tmp_path / "logs").mkdir(exist_ok=True)
    (tmp_path / "logs" / "launch.pid").write_text(str(proc.pid))
    return proc


def test_stop_not_running(tmp_path):
    shutil.copy(KIT / "stop.sh", tmp_path)
    run = subprocess.run(["bash", str(tmp_path / "stop.sh")], capture_output=True, text=True)
    assert run.returncode == 0 and "not running" in run.stdout


def test_stop_refuses_a_group_that_is_not_ours(tmp_path):
    shutil.copy(KIT / "stop.sh", tmp_path)
    proc = _own_group(tmp_path, "sleep", "30")
    try:
        run = subprocess.run(["bash", str(tmp_path / "stop.sh")], capture_output=True, text=True)
        assert run.returncode == 1
        assert proc.poll() is None
    finally:
        proc.kill()
        proc.wait()


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    return True


def test_stop_stops_our_group(tmp_path):
    # start.sh처럼 부모가 먼저 끝나는 새 세션으로 띄운다(좀비가 남지 않게)
    shutil.copy(KIT / "stop.sh", tmp_path)
    (tmp_path / "logs").mkdir()
    pid = int(subprocess.run(
        ["bash", "-c", f"setsid {sys.executable} -c 'import time; time.sleep(30)' "
                       "real_pode.launch.py > /dev/null 2>&1 & echo $!"],
        capture_output=True, text=True, check=True).stdout)
    (tmp_path / "logs" / "launch.pid").write_text(str(pid))
    try:
        time.sleep(0.3)
        run = subprocess.run(["bash", str(tmp_path / "stop.sh")], capture_output=True, text=True,
                             timeout=30)
        assert run.returncode == 0, run.stdout + run.stderr
        assert not _alive(pid)
    finally:
        if _alive(pid):
            os.kill(pid, 9)


PACKAGES = ("interfaces/fleet_interfaces", "pode/pode_fsm", "pode/pode_nav_config",
            "pode/pode_avoidance", "pode/pode_peer_obstacles", "pode/pode_scan_filter",
            "pode/pode_dock", "pode/pode_plan_keep", "pode/pode_timing_shim",
            "pode/pode_delay_comp", "pode/pode_turn_band", "pode/pode_aisle_first",
            "pode/pode_pose_relay", "pode/pode_cmd_watchdog", "pode/pode_rpp_center",
            "pode/pode_gyro_fix", "pode/pode_scan_deskew", "pode/pode_touch_guard")


def _fake_repo(tmp_path, extra=()):
    repo = tmp_path / "repo"
    for pkg in (*PACKAGES, *extra):
        (repo / pkg).mkdir(parents=True)
        (repo / pkg / "package.xml").write_text(pkg)
    (repo / "pode" / "other_pkg").mkdir()
    (repo / "pode" / "other_pkg" / "package.xml").write_text("x")
    shutil.copytree(KIT, repo / "tools" / "real_pode",
                    ignore=shutil.ignore_patterns("logs", "params", "__pycache__"))
    git = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run(git[:3] + ["init", "-q"], check=True)
    subprocess.run(git + ["add", "-A"], check=True)
    subprocess.run(git + ["commit", "-qm", "t"], check=True)
    return repo


def test_deploy_copies_only_the_kit_and_packages(tmp_path):
    repo = _fake_repo(tmp_path)
    fake = tmp_path / "bin"
    fake.mkdir()
    log = tmp_path / "calls.log"
    for tool in ("ssh", "rsync", "scp", "colcon", "ros2"):
        (fake / tool).write_text(f'#!/bin/bash\necho "{tool} $*" >> "{log}"\n')
        (fake / tool).chmod(0o755)
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}")
    run = subprocess.run(["bash", str(repo / "tools" / "real_pode" / "deploy.sh"),
                          "pinky@robot"], capture_output=True, text=True, env=env, timeout=60)
    assert run.returncode == 0, run.stdout + run.stderr
    calls = log.read_text().splitlines()
    assert not any(c.startswith(("colcon", "ros2")) for c in calls)
    assert "cd ~/nav2fleet_ws && colcon build" in run.stdout
    rsyncs = [c for c in calls if c.startswith("rsync")]
    dests = [c.split()[-1] for c in rsyncs]
    for pkg in PACKAGES:
        assert f"pinky@robot:~/nav2fleet_ws/src/{pkg}/" in dests
    assert "pinky@robot:~/nav2fleet_real/" in dests
    assert not any("other_pkg" in c for c in calls)
    for c, d in zip(rsyncs, dests, strict=True):
        path = d.split(":", 1)[1]
        assert path.startswith(("~/nav2fleet_ws/src/", "~/nav2fleet_real/"))
        if "--delete" in c:
            # 지우기는 패키지 폴더 안에서만(실행 묶음의 logs, params는 지우지 않는다)
            assert path.startswith("~/nav2fleet_ws/src/") and path != "~/nav2fleet_ws/src/"
    for c in calls:
        if c.startswith("ssh"):
            assert "rm " not in c and "colcon" not in c and "launch" not in c


def _deploy_calls(tmp_path, host, ssh_body="", **extra):
    """대역 ssh · rsync로 deploy.sh를 돌리고 (결과, 부른 줄들)을 준다."""
    repo = _fake_repo(tmp_path)
    fake = tmp_path / "bin"
    fake.mkdir()
    log = tmp_path / "calls.log"
    for tool, body in (("ssh", ssh_body), ("rsync", "")):
        (fake / tool).write_text(f'#!/bin/bash\necho "{tool} $*" >> "{log}"\n{body}\n')
        (fake / tool).chmod(0o755)
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}", **extra)
    run = subprocess.run(["bash", str(repo / "tools" / "real_pode" / "deploy.sh"), host],
                         capture_output=True, text=True, env=env, timeout=60)
    return run, (log.read_text().splitlines() if log.exists() else [])


def test_deploy_into_a_folder_never_touches_the_home_kit(tmp_path):
    # 주소 뒤 폴더: 모든 복사 · 명령이 그 폴더 안이고, 홈의 nav2fleet_*(다른 사람 작업)는 나오지 않는다
    run, calls = _deploy_calls(tmp_path, "pinky@robot:ifp_1217")
    assert run.returncode == 0, run.stdout + run.stderr
    dests = [c.split()[-1] for c in calls if c.startswith("rsync")]
    assert dests and all(d.startswith(("pinky@robot:~/ifp_1217/nav2fleet_ws/src/",
                                       "pinky@robot:~/ifp_1217/nav2fleet_real/")) for d in dests)
    assert all(c.startswith("ssh pinky@robot ") for c in calls if c.startswith("ssh"))
    assert "~/nav2fleet" not in "\n".join(calls) + run.stdout
    assert "cd ~/ifp_1217/nav2fleet_ws && colcon build" in run.stdout


@pytest.mark.parametrize("host", ["pinky@robot:", "pinky@robot:/home/pinky", "pinky@robot:..",
                                  "pinky@robot:a/b", "pinky@robot:a b", "pinky@robot:$(id)"])
def test_deploy_rejects_bad_folders(tmp_path, host):
    run, calls = _deploy_calls(tmp_path, host)
    assert run.returncode == 2 and calls == []


def test_deploy_to_home_stops_when_the_robot_has_our_own_folder(tmp_path):
    # 폴더를 빠뜨리면 다른 사람의 홈 묶음을 덮으므로 복사 전에 멈춘다. INTO_HOME=1이면 그대로 간다
    body = 'case "$*" in *"ifp_*"*) echo ifp_1217 ;; esac'
    run, calls = _deploy_calls(tmp_path, "pinky@robot", body)
    assert run.returncode == 1 and "ifp_1217" in run.stdout
    assert not any(c.startswith("rsync") for c in calls)
    (tmp_path / "again").mkdir()
    run, calls = _deploy_calls(tmp_path / "again", "pinky@robot", body, INTO_HOME="1")
    assert run.returncode == 0 and any(c.startswith("rsync") for c in calls)


# ---- lidar_free.sh: 이 로봇의 라이다를 다른 묶음이 쓰고 있으면 띄우지 않는다 ----
@pytest.fixture
def lidar_user(tmp_path):
    """라이다를 쓰는 대역: "open"은 장치 파일을 열고, "node"는 이름만 sllidar_node로 돈다."""
    procs = []
    dev = tmp_path / "ttyLIDAR"
    dev.write_text("")

    def start(kind):
        if kind == "open":
            cmd = [sys.executable, "-c", f"import time; f = open({str(dev)!r}); time.sleep(60)"]
        else:
            exe = tmp_path / "lib" / "sllidar_ros2" / "sllidar_node"
            exe.parent.mkdir(parents=True)
            shutil.copy(shutil.which("sleep"), exe)
            cmd = [str(exe), "60"]
        procs.append(subprocess.Popen(cmd, cwd=tmp_path))
        time.sleep(0.5)
        return procs[-1].pid

    yield dev, start
    for p in procs:
        p.kill()
        p.wait()


def test_lidar_free_names_the_process_that_uses_it(tmp_path, lidar_user):
    dev, start = lidar_user
    env = dict(os.environ, LIDAR_DEV=str(dev))

    def check():
        return subprocess.run([str(KIT / "lidar_free.sh")], capture_output=True, text=True,
                              env=env, timeout=30)
    assert check().returncode == 0 and check().stdout == ""
    a, b = start("open"), start("node")
    run = check()
    assert run.returncode == 1
    assert f"pid {a}, folder {tmp_path}" in run.stdout and f"pid {b}, " in run.stdout


@pytest.mark.parametrize("kind", ["open", "node"])
def test_start_refuses_while_another_stack_uses_the_lidar(tmp_path, lidar_user, kind):
    dev, use = lidar_user
    kit = tmp_path / "kit"
    kit.mkdir()
    start = _stub_kit(kit)
    env = dict(os.environ, LIDAR_DEV=str(dev))
    cmd = ["bash", str(start), "pode1", "0.1", "0.1", "0"]
    run = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=30)
    assert "ENV_REACHED" in run.stdout  # 비어 있으면 지금처럼 간다
    use(kind)
    run = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=30)
    assert run.returncode == 1 and "not started" in run.stdout and "ENV_REACHED" not in run.stdout
    # 동작 없음은 라이다를 쓰지 않으므로 막지 않는다
    run = subprocess.run(cmd, capture_output=True, text=True, env=dict(env, NO_MOTION="1"), timeout=30)
    assert "lidar is already in use" not in run.stdout


def test_deploy_needs_a_host():
    run = subprocess.run(["bash", str(KIT / "deploy.sh")], capture_output=True, text=True)
    assert run.returncode == 2


# ---- 주석은 한국어로 ----
HANGUL = re.compile("[가-힣]")


@pytest.mark.parametrize("name", ["real_pode.launch.py", "make_params.py", "cmd_watchdog.py",
                                  *SCRIPTS])
def test_comments_are_korean(name):
    for number, line in enumerate((KIT / name).read_text(encoding="utf-8").splitlines(), 1):
        stripped = line.strip()
        if number == 1 and stripped.startswith("#!"):
            continue
        if "#" not in stripped:
            continue
        comment = stripped[stripped.index("#"):] if stripped.startswith("#") else None
        if comment is None:
            match = re.search(r"\s#\s(.*)$", line)
            if not match or match.group(0).count('"') or match.group(0).count("'"):
                continue
            comment = match.group(0).strip()
        body = comment.lstrip("#").strip()
        if not body or re.fullmatch(r"-+ .* -+", body) or "noqa" in body:
            continue
        assert HANGUL.search(body), f"{name}:{number}: {line}"



# ---- NO_MOTION: 동작 없음 pode_fsm만 띄운다(설계 4.5, 2026-11-24 결정) ----
def _no_motion_start(tmp_path, args, **env_vars):
    start = _stub_kit(tmp_path)
    (tmp_path / "env.sh").write_text("return 0\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "ros2").write_text(f'#!/bin/bash\nprintf "%s\\n" "$@" > "{tmp_path}/ros2.args"\n')
    (fake / "ros2").chmod(0o755)
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}")
    for key in ("PEER_ROBOTS", "DOCK_STUB", "FIXED_LINE_CHECK", "NO_MOTION", "PLAN_KEEP"):
        env.pop(key, None)
    env.update(env_vars)
    run = subprocess.run(["bash", str(start), *args], capture_output=True, text=True, env=env,
                         timeout=30)
    seen = tmp_path / "ros2.args"
    for _ in range(50):
        if seen.exists() and seen.read_text().strip():
            break
        time.sleep(0.1)
    return run, (seen.read_text().splitlines() if seen.exists() else [])


def _no_motion_argv(ns, x, y, yaw, estop="false"):
    return ["launch", "pode_fsm", "pode_fsm.launch.py", f"namespace:={ns}", "no_motion:=true",
            f"initial_x:={x}", f"initial_y:={y}", f"initial_yaw:={yaw}", f"estop_required:={estop}"]


def _parking(name):
    # 충전 칸(P-n)은 지도의 dock_markers가 만든다(팀 #61): 노드 표가 아니라 불러온 지도에서 읽는다
    sys.path.insert(0, str(ROOT / "pc" / "fleet_core"))
    from fleet_core.fleet_map import load_fleet_map
    node = load_fleet_map("v7").nodes[name]
    return node.x, node.y, node.yaw


@pytest.mark.parametrize("ns,parking", [("pode1", "P-1"), ("pode2", "P-2"), ("pode3", "P-3")])
def test_no_motion_start_uses_the_robots_parking_spot(tmp_path, ns, parking):
    run, argv = _no_motion_start(tmp_path, [ns], NO_MOTION="1")
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv[:5] == _no_motion_argv(ns, 0, 0, 0)[:5]
    assert [float(a.split(":=")[1]) for a in argv[5:8]] == pytest.approx(_parking(parking),
                                                                        abs=1e-3)
    assert "params ok" not in run.stdout  # 속도 사본은 만들지 않는다


def test_no_motion_start_takes_an_explicit_pose(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode2", "1.0", "0.5", "0"], NO_MOTION="1")
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == _no_motion_argv("pode2", "1.0", "0.5", "0")


@pytest.mark.parametrize("args", [[], ["pode9"], ["pode1", "0.1"],
                                  ["pode1", "0.12", "0.10", "1.5708", "0.12"],
                                  ["pode1", "bad", "0", "0"], ["pode1", "0.1", "1e", "0"],
                                  ["pode1", "0.1", "0.2", ""], ["pode1", "0.1", "0.2", "--"]])
def test_no_motion_start_refuses_bad_arguments(tmp_path, args):
    run, argv = _no_motion_start(tmp_path, args, NO_MOTION="1")
    assert run.returncode == 2 and argv == []


@pytest.mark.parametrize("extra", [{"DOCK_STUB": "1"}, {"PEER_ROBOTS": "pode1,pode2"},
                                   {"PEER_ROBOTS": "0"}, {"FIXED_LINE_CHECK": "1"},
                                   {"PLAN_KEEP": "1"}, {"KEEP_TIMED": "1"}])
def test_no_motion_start_refuses_real_drive_options(tmp_path, extra):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", **extra)
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION" in run.stdout + run.stderr


@pytest.mark.parametrize("value", ["2", "yes", "true"])
def test_start_refuses_bad_no_motion(tmp_path, value):
    run, argv = _no_motion_start(tmp_path, ["pode1", "0.12", "0.10", "1.5708"], NO_MOTION=value)
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION" in run.stdout + run.stderr


@pytest.mark.parametrize("value", ["", "0"])
def test_start_no_motion_off_keeps_old_argv(tmp_path, value):
    run, argv = _no_motion_start(tmp_path, ["pode1", "0.12", "0.10", "1.5708"], NO_MOTION=value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == OLD_ARGV + KEEP


@pytest.mark.parametrize("value", [{"DOCK_STUB": "0"}, {"FIXED_LINE_CHECK": "0"},
                                   {"PEER_ROBOTS": ""}])
def test_no_motion_start_accepts_off_values(tmp_path, value):
    run, argv = _no_motion_start(tmp_path, ["pode1", "-0.5", "+1", ".25"], NO_MOTION="1", **value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == _no_motion_argv("pode1", "-0.5", "+1", ".25")


def test_stop_refuses_a_pode_fsm_launch_that_start_sh_did_not_start(tmp_path):
    # 오래된 pid 번호가 손으로 띄운 pode_fsm launch에 다시 쓰였을 때
    shutil.copy(KIT / "stop.sh", tmp_path)
    proc = _own_group(tmp_path, sys.executable, "-c", "import time; time.sleep(30)",
                      "pode_fsm.launch.py", "namespace:=pode1")
    try:
        run = subprocess.run(["bash", str(tmp_path / "stop.sh")], capture_output=True, text=True)
        assert run.returncode == 1, run.stdout + run.stderr
        assert proc.poll() is None
    finally:
        proc.kill()
        proc.wait()


def test_stop_stops_a_no_motion_group(tmp_path):
    shutil.copy(KIT / "stop.sh", tmp_path)
    (tmp_path / "logs").mkdir()
    pid = int(subprocess.run(
        ["bash", "-c", f"setsid {sys.executable} -c 'import time; time.sleep(30)' "
                       "pode_fsm pode_fsm.launch.py namespace:=pode1 no_motion:=true "
                       "initial_x:=0.12 > /dev/null 2>&1 & echo $!"],
        capture_output=True, text=True, check=True).stdout)
    (tmp_path / "logs" / "launch.pid").write_text(str(pid))
    try:
        time.sleep(0.3)
        run = subprocess.run(["bash", str(tmp_path / "stop.sh")], capture_output=True, text=True,
                             timeout=30)
        assert run.returncode == 0, run.stdout + run.stderr
        assert not _alive(pid)
    finally:
        if _alive(pid):
            os.kill(pid, 9)


# ---- 청소 로봇: follow_wall(CLEANER=1) ----
def _given_fsm(acts):
    from launch.actions import GroupAction, IncludeLaunchDescription
    inner = [x for a in acts for x in (a.get_sub_entities() if isinstance(a, GroupAction) else [a])]
    [include] = [a for a in inner if isinstance(a, IncludeLaunchDescription)]
    return dict(include.launch_arguments), inner


def test_launch_declares_follow_wall_default_false_and_passes_it_to_nav2():
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch4", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == "follow_wall"]
    assert len(decl) == 1
    assert "".join(t.text for t in decl[0].default_value) == "false"
    assert "follow_wall" in _constant("NAV2_ARGS")


def test_a_transport_robot_keeps_the_through_controller_and_no_set_parameter():
    _need_launch()
    from launch_ros.actions import SetParameter
    acts, _ = _fsm_actions("false")
    given, inner = _given_fsm(acts)
    assert given["through_controller_id"] == "FollowPathThrough"  # FIXED 그대로
    assert not [a for a in inner if isinstance(a, SetParameter)]


@pytest.mark.parametrize("dock_aside", ["false", "true"])
def test_the_cleaner_s_fsm_drives_every_forward_path_with_follow_wall(dock_aside):
    _need_launch()
    from launch.actions import GroupAction
    from launch_ros.actions import SetParameter, SetRemap
    acts, ctx = _fsm_actions(dock_aside, follow_wall="true")
    given, inner = _given_fsm(acts)
    assert given["through_controller_id"] == ""
    [group] = [a for a in acts if isinstance(a, GroupAction)]
    [setter] = [a for a in group.get_sub_entities() if isinstance(a, SetParameter)]
    setter.execute(ctx)
    assert ctx.launch_configurations["global_params"] == [("controller_id", "FollowWall")]
    assert bool([a for a in inner if isinstance(a, SetRemap)]) is (dock_aside == "true")


@pytest.mark.parametrize("extra, want", [({}, []), ({"CLEANER": "0"}, []),
                                         ({"CLEANER": "1"}, ["follow_wall:=true"])])
def test_start_cleaner(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("follow_wall:=")] == want


def test_start_refuses_bad_cleaner(tmp_path):
    run, args = _start_args(tmp_path, {"CLEANER": "yes"})
    assert run.returncode == 2 and "bad CLEANER" in run.stdout and args is None


# ---- 실물 MPPI 측정: MPPI=1 -> mppi_timed:=true (FollowPathMPPI L1 + TimingShim) ----
@pytest.mark.parametrize("extra, want", [({}, []), ({"MPPI": ""}, []), ({"MPPI": "0"}, []),
                                         ({"MPPI": "1"}, ["mppi_timed:=true"])])
def test_start_mppi(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("mppi_timed:=")] == want


@pytest.mark.parametrize("value", ["yes", "true", "2", "1;rm", " 1"])
def test_start_refuses_bad_mppi(tmp_path, value):
    run, args = _start_args(tmp_path, {"MPPI": value})
    assert run.returncode == 2 and "bad MPPI" in run.stdout and args is None
    assert "params ok" not in run.stdout


def test_start_refuses_mppi_with_the_cleaner(tmp_path):
    # 청소 로봇은 Nav2 goal을 쓰지 않아 MPPI를 잴 수 없다: 함께 켜면 거절한다
    run, args = _start_args(tmp_path, {"MPPI": "1", "CLEANER": "1"})
    assert run.returncode == 2 and "MPPI=1" in run.stdout and "CLEANER" in run.stdout
    assert args is None and "params ok" not in run.stdout


def test_no_motion_start_refuses_mppi(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", MPPI="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION" in run.stdout + run.stderr


def test_launch_declares_mppi_timed_default_false_and_passes_it_to_nav2():
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch5", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == "mppi_timed"]
    assert len(decl) == 1
    assert "".join(t.text for t in decl[0].default_value) == "false"
    assert "mppi_timed" in _constant("NAV2_ARGS")


def test_deploy_copies_the_timing_shim_package():
    assert "pode/pode_timing_shim" in _deploy_packages()


# ---- 통로 먼저: AISLE_FIRST=1 -> aisle_first:=true (기본 끔) ----
def _aisle_pkg(tmp_path):
    """pode_aisle_first가 빌드된 대역 설치 경로(share/pode_aisle_first/package.xml)."""
    prefix = tmp_path / "aisle_prefix"
    (prefix / "share" / "pode_aisle_first").mkdir(parents=True)
    (prefix / "share" / "pode_aisle_first" / "package.xml").write_text("<package/>\n")
    return {"AMENT_PREFIX_PATH": str(prefix)}


@pytest.mark.parametrize("extra, want", [({}, []), ({"AISLE_FIRST": ""}, []),
                                         ({"AISLE_FIRST": "0"}, []),
                                         ({"AISLE_FIRST": "1"}, ["aisle_first:=true"])])
def test_start_aisle_first(tmp_path, extra, want):
    run, args = _start_args(tmp_path, {**_aisle_pkg(tmp_path), **extra})
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("aisle_first:=")] == want


@pytest.mark.parametrize("value", ["yes", "true", "2", " 1"])
def test_start_refuses_bad_aisle_first(tmp_path, value):
    run, args = _start_args(tmp_path, {"AISLE_FIRST": value})
    assert run.returncode == 2 and "bad AISLE_FIRST" in run.stdout and args is None
    assert "params ok" not in run.stdout


def test_no_motion_start_refuses_aisle_first(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", AISLE_FIRST="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION" in run.stdout + run.stderr


def test_start_refuses_aisle_first_on_the_cleaner(tmp_path):
    # 통로 먼저는 운반 로봇만(청소 로봇은 건드리지 않는다)
    run, args = _start_args(tmp_path, {"AISLE_FIRST": "1", "CLEANER": "1"})
    assert run.returncode == 2 and "AISLE_FIRST=1 does not take CLEANER=1" in run.stdout
    assert args is None and "params ok" not in run.stdout


def test_start_passes_aisle_first_with_the_demo_controller(tmp_path):
    # 시연 묶음(NAV_CTL=a3g)과 함께: 두 인자가 다 launch에 간다
    run, args = _start_args(tmp_path, {"AISLE_FIRST": "1", "NAV_CTL": "a3g", **_aisle_pkg(tmp_path)})
    assert run.returncode == 0, run.stdout + run.stderr
    assert "aisle_first:=true" in args
    assert "goal_controller:=FollowPathMPPI_G_settle_A3_e_f_g" in args
    assert "aisle first on" in run.stdout


@pytest.mark.parametrize("extra", [{}, {"AMENT_PREFIX_PATH": "/nonexistent"}])
def test_start_aisle_first_needs_the_package_built(tmp_path, extra):
    # pode_aisle_first가 이 로봇에 빌드돼 있지 않으면 launch 전에 멈춘다(ros2 안 부름)
    run, args = _start_args(tmp_path, {"AISLE_FIRST": "1", **extra})
    assert run.returncode == 1 and "needs pode_aisle_first" in run.stdout, run.stdout + run.stderr
    assert args is None


def test_launch_declares_aisle_first_default_false_and_passes_it_to_nav2():
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch6", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == "aisle_first"]
    assert len(decl) == 1
    assert "".join(t.text for t in decl[0].default_value) == "false"
    assert "aisle_first" in _constant("NAV2_ARGS")


def test_deploy_copies_the_aisle_first_package():
    assert "pode/pode_aisle_first" in _deploy_packages()


# ---- 통로 가운데 맞추기: RPP_CENTER=1 -> rpp_center:=true (기본 끔) ----
def _center_pkg(tmp_path):
    share = tmp_path / "center_prefix" / "share" / "pode_rpp_center"
    share.mkdir(parents=True)
    (share / "package.xml").write_text("<package/>\n")
    return {"AMENT_PREFIX_PATH": str(tmp_path / "center_prefix")}


@pytest.mark.parametrize("extra, want", [({}, []), ({"RPP_CENTER": ""}, []),
                                         ({"RPP_CENTER": "0"}, []),
                                         ({"RPP_CENTER": "1"}, ["rpp_center:=true"])])
def test_start_rpp_center(tmp_path, extra, want):
    run, args = _start_args(tmp_path, {**_center_pkg(tmp_path), **extra})
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("rpp_center:=")] == want
    assert ("rpp center on" in run.stdout) == bool(want)


@pytest.mark.parametrize("value", ["yes", "true", "2", " 1"])
def test_start_refuses_bad_rpp_center(tmp_path, value):
    run, args = _start_args(tmp_path, {"RPP_CENTER": value})
    assert run.returncode == 2 and "bad RPP_CENTER" in run.stdout and args is None


def test_start_refuses_rpp_center_on_the_cleaner_and_without_motion(tmp_path):
    run, args = _start_args(tmp_path, {"RPP_CENTER": "1", "CLEANER": "1"})
    assert run.returncode == 2 and "RPP_CENTER=1 does not take CLEANER=1" in run.stdout
    assert args is None


def test_no_motion_start_refuses_rpp_center(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", RPP_CENTER="1")
    assert run.returncode == 2 and argv == []


def test_start_rpp_center_needs_the_package_built(tmp_path):
    run, args = _start_args(tmp_path, {"RPP_CENTER": "1", "AMENT_PREFIX_PATH": "/nonexistent"})
    assert run.returncode == 1 and "needs pode_rpp_center" in run.stdout, run.stdout + run.stderr
    assert args is None


def test_rpp_center_goes_to_nav2_and_the_package_is_deployed():
    assert "rpp_center" in _constant("NAV2_ARGS")
    assert "pode/pode_rpp_center" in _deploy_packages()


# ---- AMCL 바퀴 믿음 값: AMCL_ALPHA -> make_params.py --amcl-alpha (기본은 파일 값) ----
def test_amcl_alpha_changes_only_alpha1_to_4(tmp_path):
    m = _make_params()
    base, _ = m.write_params(0.12, tmp_path / "a")
    for same in (None, ""):
        out, _ = m.write_params(0.12, tmp_path / "b", amcl_alpha=same)
        assert out.read_bytes() == base.read_bytes()
    out, _ = m.write_params(0.12, tmp_path / "c", amcl_alpha="0.05")
    want, got = (yaml.safe_load(p.read_text("utf-8")) for p in (base, out))
    for i in (1, 2, 3, 4):
        want["amcl"]["ros__parameters"][f"alpha{i}"] = 0.05
    assert got == want


@pytest.mark.parametrize("value", ["0", "0.04", "0.41", "5", "-0.1", "nan", "x", "0.05,0.1"])
def test_amcl_alpha_refuses_values_outside_the_measured_range(tmp_path, value):
    with pytest.raises(ValueError, match="amcl alpha"):
        _make_params().write_params(0.12, tmp_path / "p", amcl_alpha=value)
    assert not (tmp_path / "p").exists()


def test_start_passes_amcl_alpha_to_make_params(tmp_path):
    kit_print = "import sys; print('params', ' '.join(sys.argv[1:]))\n"
    run, args = _start_args(tmp_path, {"AMCL_ALPHA": "0.05"}, make_params=kit_print)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "--amcl-alpha 0.05" in run.stdout and "amcl alpha1 ~ 4: 0.05" in run.stdout


def test_start_without_amcl_alpha_keeps_the_file_values(tmp_path):
    kit_print = "import sys; print('params', ' '.join(sys.argv[1:]))\n"
    run, args = _start_args(tmp_path, {"AMCL_ALPHA": ""}, make_params=kit_print)
    assert run.returncode == 0 and "--amcl-alpha" not in run.stdout


@pytest.mark.parametrize("extra", [{"AMCL_ALPHA": "0.05"}, {"EKF": "1"}, {"SCAN_DESKEW": "1"}])
def test_no_motion_start_refuses_localization_switches(tmp_path, extra):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", **extra)
    assert run.returncode == 2 and argv == []


# ---- MPPI 갇힘(results/2026-12-18/mppi_stuck): NAV_PROGRESS_S -> --progress-s, MPPI_REGEN=1 -> --mppi-regen ----
def test_progress_s_changes_only_the_progress_checker(tmp_path):
    m = _make_params()
    base, _ = m.write_params(0.12, tmp_path / "a", nav_ctl="a3g")
    for same in (None, ""):
        out, _ = m.write_params(0.12, tmp_path / "b", nav_ctl="a3g", progress_s=same)
        assert out.read_bytes() == base.read_bytes()
    out, _ = m.write_params(0.12, tmp_path / "c", nav_ctl="a3g", progress_s="3")
    want, got = (yaml.safe_load(p.read_text("utf-8")) for p in (base, out))
    want["controller_server"]["ros__parameters"]["progress_checker"] = {
        "plugin": "nav2_controller::PoseProgressChecker", "required_movement_radius": 0.05,
        "movement_time_allowance": 3.0, "required_movement_angle": 0.5}
    assert got == want


# "3\n": 정규식 $는 끝 줄바꿈 앞에서도 맞아, 받아들이면 robots.sh가 원격 명령에 줄바꿈을 그대로 넣는다
@pytest.mark.parametrize("value", ["0", "1.9", "10.5", "-3", "nan", "x", "3,4", "3\n", "3.0\n", " 3"])
def test_progress_s_refuses_values_outside_the_range(tmp_path, value):
    with pytest.raises(ValueError, match="progress time"):
        _make_params().write_params(0.12, tmp_path / "p", progress_s=value)
    assert not (tmp_path / "p").exists()


def test_progress_s_refuses_a_checker_that_is_not_the_plain_one():
    m = _make_params()
    text = (ROOT / "pode/pode_nav_config/params/nav2_params.yaml").read_text("utf-8")
    once = m.with_progress(text, 3.0)
    with pytest.raises(RuntimeError, match="progress_checker"):
        m.with_progress(once, 4.0)


def test_mppi_regen_turns_on_every_mppi_block_and_nothing_else(tmp_path):
    m = _make_params()
    base, _ = m.write_params(0.12, tmp_path / "a", nav_ctl="a3g")
    out, _ = m.write_params(0.12, tmp_path / "b", nav_ctl="a3g", mppi_regen=True)
    want, got = (yaml.safe_load(p.read_text("utf-8")) for p in (base, out))
    ctl = want["controller_server"]["ros__parameters"]
    names = [n for n, b in ctl.items() if isinstance(b, dict) and "regenerate_noises" in b]
    assert "FollowPathMPPI_G_settle_A3_e_f_g" in names and len(names) == 2
    for n in names:
        assert ctl[n]["regenerate_noises"] is False
        ctl[n]["regenerate_noises"] = True
    assert got == want


def test_mppi_regen_refuses_params_without_an_mppi_block():
    m = _make_params()
    text = "controller_server:\n  ros__parameters:\n    FollowPath:\n      plugin: x\n"
    with pytest.raises(ValueError, match="mppi-regen"):
        m.with_mppi_regen(text)


def test_start_passes_the_mppi_stuck_switches_to_make_params(tmp_path):
    kit_print = "import sys; print('params', ' '.join(sys.argv[1:]))\n"
    run, args = _start_args(tmp_path, {"NAV_PROGRESS_S": "3", "MPPI_REGEN": "1"}, make_params=kit_print)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "--progress-s 3" in run.stdout and "--mppi-regen" in run.stdout
    assert "nav progress check: 3 s" in run.stdout and "mppi regenerate_noises on" in run.stdout


def test_start_without_the_mppi_stuck_switches_keeps_the_file_values(tmp_path):
    kit_print = "import sys; print('params', ' '.join(sys.argv[1:]))\n"
    run, args = _start_args(tmp_path, {"NAV_PROGRESS_S": "", "MPPI_REGEN": "0"}, make_params=kit_print)
    assert run.returncode == 0
    assert "--progress-s" not in run.stdout and "--mppi-regen" not in run.stdout


@pytest.mark.parametrize("extra", [{"NAV_PROGRESS_S": "3"}, {"MPPI_REGEN": "1"}, {"MPPI_REGEN": "yes"}])
def test_start_refuses_the_mppi_stuck_switches_on_the_cleaner_or_bad(tmp_path, extra):
    bad = extra.get("MPPI_REGEN") == "yes"
    run, args = _start_args(tmp_path, {**extra, **({} if bad else {"CLEANER": "1"})})
    assert run.returncode == 2, run.stdout + run.stderr
    assert ("bad MPPI_REGEN" if bad else "transport robots only") in run.stdout
    assert args is None


@pytest.mark.parametrize("extra", [{"NAV_PROGRESS_S": "3"}, {"MPPI_REGEN": "1"}])
def test_no_motion_start_refuses_the_mppi_stuck_switches(tmp_path, extra):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", **extra)
    assert run.returncode == 2 and argv == []


# ---- 바퀴 + 자이로 EKF: EKF=1 -> ekf:=true (기본 끔). launch 연결은 test_real_pode_ekf.py ----
def _ekf_prefix(tmp_path, imu="without software reset", skip=""):
    prefix = tmp_path / "ekf_prefix"
    for exe, body in (("robot_localization/ekf_node", "x"), ("pode_gyro_fix/gyro_fix", "x"),
                      ("pinky_imu_bno055/main_node", imu)):
        if skip and exe.startswith(skip):
            continue
        f = prefix / "lib" / exe
        f.parent.mkdir(parents=True)
        f.write_text(body)
        f.chmod(0o755)
    return {"AMENT_PREFIX_PATH": str(prefix), "NO_JSP": "1"}


@pytest.mark.parametrize("extra, want", [({}, []), ({"EKF": ""}, []), ({"EKF": "0"}, []),
                                         ({"EKF": "1"}, ["ekf:=true"])])
def test_start_ekf(tmp_path, extra, want):
    run, args = _start_args(tmp_path, {**_ekf_prefix(tmp_path), **extra})
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("ekf:=")] == want


def test_start_ekf_refuses_bad_values_and_needs_no_jsp(tmp_path):
    run, args = _start_args(tmp_path, {"EKF": "yes"})
    assert run.returncode == 2 and "bad EKF" in run.stdout and args is None
    run = subprocess.run(["bash", str(KIT / "start.sh"), "pode1", "0", "0", "0"], text=True,
                         capture_output=True, env={"PATH": "/usr/bin:/bin", "EKF": "1"}, timeout=30)
    assert run.returncode == 2 and "EKF=1 needs NO_JSP=1" in run.stdout


@pytest.mark.parametrize("kind, said", [
    ({"skip": "robot_localization"}, "needs robot_localization"),
    ({"skip": "pode_gyro_fix"}, "needs pode_gyro_fix"),
    ({"skip": "pinky_imu_bno055"}, "needs the patched pinky_imu_bno055"),
    ({"imu": "maker node, deg/s"}, "needs the patched pinky_imu_bno055")])
def test_start_ekf_needs_every_part(tmp_path, kind, said):
    run, args = _start_args(tmp_path, {**_ekf_prefix(tmp_path, **kind), "EKF": "1"})
    assert run.returncode == 1 and said in run.stdout, run.stdout + run.stderr
    assert args is None


def test_deploy_copies_the_gyro_fix_package():
    assert "pode/pode_gyro_fix" in _deploy_packages()


# ---- 스캔 번짐 펴기: SCAN_DESKEW=1 -> scan_deskew:=true (기본 끔) ----
@pytest.mark.parametrize("extra, want", [({}, []), ({"SCAN_DESKEW": ""}, []), ({"SCAN_DESKEW": "0"}, []),
                                         ({"SCAN_DESKEW": "1"}, ["scan_deskew:=true"]),
                                         ({"SCAN_DESKEW": "1", "CLEANER": "1"}, ["scan_deskew:=true"])])
def test_start_scan_deskew(tmp_path, extra, want):
    exe = tmp_path / "dk" / "lib" / "pode_scan_deskew" / "scan_deskew"
    exe.parent.mkdir(parents=True)
    exe.write_text("x")
    exe.chmod(0o755)
    run, args = _start_args(tmp_path, {"AMENT_PREFIX_PATH": str(tmp_path / "dk"), **extra})
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("scan_deskew:=")] == want


def test_start_scan_deskew_refuses_bad_values_and_needs_the_package(tmp_path):
    run, args = _start_args(tmp_path, {"SCAN_DESKEW": "1", "AMENT_PREFIX_PATH": "/nonexistent"})
    assert run.returncode == 1 and "needs pode_scan_deskew" in run.stdout and args is None
    run = subprocess.run(["bash", str(KIT / "start.sh"), "pode1", "0", "0", "0"], text=True,
                         capture_output=True, env={"PATH": "/usr/bin:/bin", "SCAN_DESKEW": "yes"}, timeout=30)
    assert run.returncode == 2 and "bad SCAN_DESKEW" in run.stdout


@pytest.mark.parametrize("on", ["true", "false"])
def test_scan_deskew_moves_the_lidar_only_when_on(on):
    # 켜면 제조사 무리의 scan이 scan_raw로 비키고 펴기 노드가 뜬다. 끄면 둘 다 없다
    _need_launch()
    from launch_ros.actions import Node, SetRemap
    assert _declared_default("scan_deskew") == "false"
    ld, inner, ctx = _bringup_group("true", scan_deskew=on)
    moved = [a for a in inner if isinstance(a, SetRemap) and _on(a, ctx) and _s(ctx, a.src) == "scan"]
    nodes = [a for a in ld.entities if isinstance(a, Node) and _s(ctx, a.node_package) == "pode_scan_deskew"
             and _on(a, ctx)]
    assert [_s(ctx, a.dst) for a in moved] == (["scan_raw"] if on == "true" else [])
    assert len(nodes) == (1 if on == "true" else 0)
    for ekf, want in (("false", "tf"), ("true", "tf_wheel")):  # EKF를 켜도 바퀴 TF로 편다
        ctx.launch_configurations["ekf"] = ekf
        assert [_remaps(n, ctx) for n in nodes] == [[("tf", want)]] * len(nodes)


def test_deploy_fails_when_a_listed_package_is_missing_from_head(tmp_path):
    # 목록 패키지가 HEAD에 없으면 건너뛰지 않고 멈춘다(로봇에 옛 사본이 남아 섞이지 않게)
    repo = _fake_repo(tmp_path)
    git = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run(git + ["rm", "-rq", "pode/pode_timing_shim"], check=True)
    subprocess.run(git + ["commit", "-qm", "drop"], check=True)
    fake = tmp_path / "bin"
    fake.mkdir()
    log = tmp_path / "calls.log"
    for tool in ("ssh", "rsync"):
        (fake / tool).write_text(f'#!/bin/bash\necho "{tool} $*" >> "{log}"\n')
        (fake / tool).chmod(0o755)
    env = dict(os.environ, PATH=f"{fake}:{os.environ['PATH']}")
    run = subprocess.run(["bash", str(repo / "tools" / "real_pode" / "deploy.sh"),
                          "pinky@robot"], capture_output=True, text=True, env=env, timeout=60)
    assert run.returncode != 0
    assert not log.exists() or "rsync" not in log.read_text()


# ---- cpu_log.py: Nav2 컨테이너 프로세스 · 스레드 CPU와 온도 · 쓰로틀 ----
def _fake_proc(root, ticks):
    """ticks: {(pid, tid): (이름, utime+stime), "board": (바쁜, 쉰)}.
    pid 같은 tid가 프로세스 전체."""
    root.mkdir(exist_ok=True)
    busy, idle = ticks.get("board", (0, 1000))
    (root / "stat").write_text(f"cpu  {busy} 0 0 {idle} 0 0 0 0 0 0\n")
    cmds = {100: "/opt/ros/jazzy/lib/rclcpp_components/component_container_isolated\0--ros-args",
            200: "python3\0other"}
    for (pid, tid), (name, used) in ((k, v) for k, v in ticks.items() if k != "board"):
        line = f"{tid} ({name}) S 1 1 1 0 -1 0 0 0 0 0 {used} 0 0 0 20 0 1 0 0\n"
        base = root / str(pid)
        (base / "task" / str(tid)).mkdir(parents=True, exist_ok=True)
        (base / "cmdline").write_text(cmds[pid])
        (base / "task" / str(tid) / "stat").write_text(line)
        if pid == tid:
            (base / "stat").write_text(line)


def test_cpu_log_writes_process_thread_and_board_rows(tmp_path, monkeypatch):
    import cpu_log
    proc = tmp_path / "proc"
    hz = os.sysconf("SC_CLK_TCK")
    _fake_proc(proc, {(100, 100): ("component_conta", 0), (100, 101): ("component_conta", 0),
                      (200, 200): ("python3", 0), "board": (0, 1000)})
    before = cpu_log.snapshot(proc, cpu_log.DEFAULT_MATCH)
    _fake_proc(proc, {(100, 100): ("component_conta", hz), (100, 101): ("component_conta", hz // 2),
                      (200, 200): ("python3", hz), "board": (500, 2000)})
    after = cpu_log.snapshot(proc, cpu_log.DEFAULT_MATCH)
    monkeypatch.setattr(cpu_log, "_vcgencmd", lambda *a: {
        ("measure_temp",): "temp=61.3'C", ("get_throttled",): "throttled=0x50000"}[a])
    out = cpu_log.rows(2.0, before, after, 1.0, hz)
    got = {(r["kind"], r["pid"], r["tid"]): r for r in out}
    assert set(got) == {("proc", 100, 100), ("thread", 100, 100), ("thread", 100, 101),
                        ("board", "", "")}  # 다른 프로세스(200)는 빠진다
    assert got[("proc", 100, 100)]["cpu_pct"] == "100.0"
    assert got[("thread", 100, 101)]["cpu_pct"] == f"{100.0 * (hz // 2) / hz:.1f}"
    board = got[("board", "", "")]
    assert board["temp_c"] == "61.3" and board["throttled"] == "0x50000"
    assert board["cpu_pct"] == f"{100 * 500 / 1500:.1f}"


def test_cpu_log_survives_a_container_that_exits_while_its_threads_are_listed(tmp_path,
                                                                             monkeypatch):
    # is_dir() 뒤, task 폴더를 여는 사이에 컨테이너가 끝나면 그 프로세스만 빼고 계속 잰다
    import cpu_log
    proc = tmp_path / "proc"
    _fake_proc(proc, {(100, 100): ("component_conta", 5), (100, 101): ("component_conta", 5)})
    gone = proc / "100" / "task"
    real_iterdir = cpu_log.Path.iterdir

    def iterdir(self):
        if self == gone:
            raise FileNotFoundError(str(self))
        return real_iterdir(self)

    monkeypatch.setattr(cpu_log.Path, "iterdir", iterdir)
    snap = cpu_log.snapshot(proc, cpu_log.DEFAULT_MATCH)
    assert ("proc", 100, 100) in snap["tasks"]
    assert not any(kind == "thread" for kind, _, _ in snap["tasks"])


def test_cpu_log_without_vcgencmd_leaves_the_board_fields_empty(tmp_path):
    proc = tmp_path / "proc"
    _fake_proc(proc, {(100, 100): ("component_conta", 5)})
    out = tmp_path / "cpu.csv"
    env = dict(os.environ, PATH="/usr/bin:/bin")  # vcgencmd 없음
    run = subprocess.run([sys.executable, str(KIT / "cpu_log.py"), "--out", str(out),
                          "--interval", "0.05", "--duration", "0.12", "--proc", str(proc)],
                         capture_output=True, text=True, env=env, timeout=30)
    assert run.returncode == 0, run.stderr
    import csv
    with out.open(encoding="utf-8") as f:
        table = list(csv.DictReader(f))
    assert table and set(table[0]) == {"t_s", "kind", "pid", "tid", "name", "cpu_pct", "temp_c",
                                       "throttled"}
    assert {r["kind"] for r in table} == {"proc", "thread", "board"}
    assert all(r["temp_c"] == "" and r["throttled"] == "" for r in table if r["kind"] == "board")


@pytest.mark.parametrize("bad", [["--interval", "0"], ["--duration", "-1"]])
def test_cpu_log_refuses_bad_timing(tmp_path, bad):
    run = subprocess.run([sys.executable, str(KIT / "cpu_log.py"), "--out",
                          str(tmp_path / "x.csv"), *bad], capture_output=True, text=True)
    assert run.returncode == 2


# ---- 시작 자리 확인: 기본 켬, LOC_TRUST=0이면 loc_trust:=false ----
@pytest.mark.parametrize("extra, want", [({}, []), ({"LOC_TRUST": ""}, []), ({"LOC_TRUST": "1"}, []),
                                         ({"LOC_TRUST": "0"}, ["loc_trust:=false"])])
def test_start_loc_trust(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("loc_trust:=")] == want


@pytest.mark.parametrize("value", ["yes", "false", "2", " 0"])
def test_start_refuses_bad_loc_trust(tmp_path, value):
    run, args = _start_args(tmp_path, {"LOC_TRUST": value})
    assert run.returncode == 2 and "bad LOC_TRUST" in run.stdout and args is None


def test_launch_declares_loc_trust_default_true_and_passes_it_to_pode_fsm():
    import importlib.util
    _need_launch()
    from launch.actions import DeclareLaunchArgument
    spec = importlib.util.spec_from_file_location("real_pode_launch_lt", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    decl = [a for a in mod.generate_launch_description().entities
            if isinstance(a, DeclareLaunchArgument) and a.name == "loc_trust"]
    assert len(decl) == 1
    assert "".join(t.text for t in decl[0].default_value) == "true"
    assert "loc_trust" in _constant("FSM_ARGS")


@pytest.mark.parametrize("value", ["true", "false"])
def test_launch_hands_loc_trust_to_pode_fsm(value):
    _need_launch()
    from launch.actions import IncludeLaunchDescription
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    acts, ctx = _fsm_actions("false", loc_trust=value)
    include = next(a for a in acts if isinstance(a, IncludeLaunchDescription))
    given = {k: perform_substitutions(ctx, normalize_to_list_of_substitutions(v))
             for k, v in include.launch_arguments}
    assert given["loc_trust"] == value


@pytest.mark.parametrize("keep, topic", [("true", "plan_kept"), ("false", "plan")])
def test_launch_hands_pode_fsm_the_plan_topic_of_the_keeper_setting(keep, topic):
    """plan_keep:=false(PLAN_KEEP=0, 키트 청소 로봇)면 길 유지 노드가 없어 plan_kept가 나오지 않는다.
    pode_fsm은 그때 planner의 plan을 읽어야 nav_goal 구간 길(MovePlan)을 관제에 보고한다(시뮬 launch_parts와 같다)."""
    _need_launch()
    from launch.actions import IncludeLaunchDescription
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    acts, ctx = _fsm_actions("false", plan_keep=keep)
    include = next(a for a in acts if isinstance(a, IncludeLaunchDescription))
    given = {k: perform_substitutions(ctx, normalize_to_list_of_substitutions(v))
             for k, v in include.launch_arguments}
    assert given["move_plan_source_topic"] == topic


def test_a_launch_without_the_keeper_argument_keeps_the_kept_plan_topic():
    """plan_keep을 선언하지 않고 _fsm만 부르는 launch(PROBE_LAUNCH 등)는 79b1141d1 전처럼 plan_kept다.
    전에는 이 인자를 읽지 않았으므로, 없는 인자로 launch가 깨지면 안 된다."""
    _need_launch()
    from launch.actions import IncludeLaunchDescription
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    acts, ctx = _fsm_actions("false", plan_keep=None)
    include = next(a for a in acts if isinstance(a, IncludeLaunchDescription))
    given = {k: perform_substitutions(ctx, normalize_to_list_of_substitutions(v))
             for k, v in include.launch_arguments}
    assert given["move_plan_source_topic"] == "plan_kept"


# ---- joint_state_publisher 끄기(12-15): 기본 켬, false면 bringup을 jsp만 빼고 펼친다 ----
# 핑키 bringup_robot.launch.xml · upload_robot.launch.py(실물 pode3에서 읽음)의 값. false 펼침은 이 값과 같아야 한다
PINKY_LIDAR_ARGS = {"serial_port": "/dev/ttyS0", "frame_id": "rplidar_link", "inverted": "false",
                    "angle_compensate": "true", "scan_mode": "DenseBoost"}


def _bringup_group(jsp=None, joint_states="true", scan_deskew="false"):
    """제조사 bringup GroupAction의 안쪽 액션과 그 범위의 문맥(패키지 경로는 대역)."""
    import importlib.util
    _need_launch()
    from launch import LaunchContext
    from launch.actions import GroupAction
    from launch.substitutions import TextSubstitution
    spec = importlib.util.spec_from_file_location("real_pode_launch_jsp", KIT / "real_pode.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.get_package_share_directory = lambda name: "/nonexistent/" + name
    if hasattr(mod, "FindPackageShare"):
        mod.FindPackageShare = lambda name: TextSubstitution(text="/share/" + name)
    ld = mod.generate_launch_description()
    group = next(a for a in ld.entities if isinstance(a, GroupAction))
    ctx = LaunchContext()
    ctx.launch_configurations.update(namespace="pode3", bringup_joint_states=joint_states, ekf="false",
                                     scan_deskew=scan_deskew)
    if jsp is not None:
        ctx.launch_configurations["joint_state_publisher"] = jsp
    return ld, list(group._GroupAction__actions), ctx  # 무리에 적은 액션 그대로(범위 액션 없이)


def _where(include, ctx):
    from launch.utilities import perform_substitutions
    src = include.launch_description_source
    return perform_substitutions(ctx, src._LaunchDescriptionSource__location)


def _on(action, ctx):
    return action.condition is None or action.condition.evaluate(ctx)


def test_launch_declares_joint_state_publisher_default_true():
    assert _declared_default("joint_state_publisher") == "true"


def test_launch_jsp_true_keeps_the_bringup_include_as_it_was():
    _need_launch()
    from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node, PushRosNamespace, SetRemap
    _, inner, ctx = _bringup_group("true")
    live = [a for a in inner if _on(a, ctx)]
    assert [type(a) for a in live] == [PushRosNamespace, SetRemap, SetRemap, SetLaunchConfiguration,
                                       IncludeLaunchDescription]
    inc = live[-1]
    assert _where(inc, ctx) == "/nonexistent/pinky_bringup/launch/bringup_robot.launch.xml"
    assert list(inc.launch_arguments) == []
    assert perform_substitutions(ctx, live[3].name) == "namespace"
    assert perform_substitutions(ctx, live[3].value) == ""
    assert not any(isinstance(a, Node) for a in live)


def _s(ctx, value):
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    return None if value is None else perform_substitutions(ctx, normalize_to_list_of_substitutions(value))


def _node(nodes, executable):
    ctx = nodes[0][1]
    hit = [n for n, _ in nodes if _s(ctx, n.node_executable) == executable]
    assert len(hit) == 1, executable
    return hit[0]


def _params(node, ctx):
    """Node 파라미터를 launch_ros가 노드에 넘기는 값으로 푼다(robot_description은 xacro 명령 글자로)."""
    from launch.substitutions import Command
    from launch.utilities import perform_substitutions
    from launch_ros.utilities import evaluate_parameters
    out = []
    for p in node._Node__parameters:
        if isinstance(p, dict):
            p = dict(p)
            for key in [k for k in p if _s(ctx, list(k)) == "robot_description"]:
                (cmd,) = p.pop(key)
                assert isinstance(cmd, Command)
                out.append({"robot_description(cmd)": perform_substitutions(ctx, cmd.command)})
        out.extend(evaluate_parameters(ctx, [p]))
    return out


def test_launch_jsp_false_expands_the_bringup_without_jsp():
    _need_launch()
    from launch.actions import GroupAction, IncludeLaunchDescription, SetLaunchConfiguration
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    from launch_ros.actions import Node, PushRosNamespace, SetRemap
    _, inner, ctx = _bringup_group("false")
    live = [a for a in inner if _on(a, ctx)]
    # 범위(이름공간 · tf remap · namespace "")는 그대로, bringup xml은 넣지 않는다
    assert [type(a) for a in live[:4]] == [PushRosNamespace, SetRemap, SetRemap, SetLaunchConfiguration]
    live[3].execute(ctx)  # 무리 안의 namespace ""를 문맥에 건다(launch가 펼친 것보다 먼저 한다)
    assert ctx.launch_configurations["namespace"] == ""
    rest = []
    for a in live[4:]:  # 펼친 것이 범위 없는 무리면 그 안을 본다
        if isinstance(a, GroupAction):
            assert a._GroupAction__scoped is False
            rest.extend(a._GroupAction__actions)
        else:
            rest.append(a)
    rest = [a for a in rest if _on(a, ctx)]
    includes = [a for a in rest if isinstance(a, IncludeLaunchDescription)]
    nodes = [(a, ctx) for a in rest if isinstance(a, Node)]
    assert len(includes) == 1 and len(nodes) == 3 and len(rest) == 4
    # 라이다
    lidar = includes[0]
    assert _where(lidar, ctx) == "/share/sllidar_ros2/launch/sllidar_c1_launch.py"
    got = {perform_substitutions(ctx, normalize_to_list_of_substitutions(k)):
           perform_substitutions(ctx, normalize_to_list_of_substitutions(v))
           for k, v in lidar.launch_arguments}
    assert got == PINKY_LIDAR_ARGS
    # jsp 없음
    exes = sorted(_s(ctx, n.node_executable) for n, _ in nodes)
    assert exes == ["battery_publisher", "bringup", "robot_state_publisher"]
    # robot_state_publisher: upload_robot.launch.py(namespace "", is_sim false, cam_tilt_deg 0)와 같은 값
    rsp = _node(nodes, "robot_state_publisher")
    assert _s(ctx, rsp.node_package) == "robot_state_publisher"
    assert _s(ctx, rsp._Node__node_name) == "robot_state_publisher"
    assert _s(ctx, rsp._Node__node_namespace) == ""
    assert _params(rsp, ctx) == [
        {"robot_description(cmd)": "xacro /share/pinky_description/urdf/robot.urdf.xacro"
                                   " namespace:= is_sim:=false cam_tilt_deg:=0"},
        {"ignore_timestamp": False, "use_sim_time": False, "frame_prefix": ""}]
    # bringup: params 파일 다음에 바퀴 두 값(xml이 넘기는 순서 · 형)
    br = _node(nodes, "bringup")
    assert _s(ctx, br.node_package) == "pinky_bringup"
    assert br._Node__node_name is None and br._Node__node_namespace is None
    params = _params(br, ctx)
    assert params[1:] == [{"wheel_radius": 0.027}, {"wheel_separation": 0.0961}]
    assert len(params) == 3 and str(params[0]) == "/share/pinky_bringup/config/pinky_params.yaml"
    bat = _node(nodes, "battery_publisher")
    assert _s(ctx, bat.node_package) == "pinky_bringup"
    assert bat._Node__node_name is None and bat._Node__parameters == []


def test_launch_jsp_false_keeps_shutdown_and_the_rest_of_the_launch():
    _need_launch()
    from launch.actions import RegisterEventHandler
    ld_t, _, _ = _bringup_group("true")
    ld_f, _, _ = _bringup_group("false")
    assert [type(a) for a in ld_t.entities] == [type(a) for a in ld_f.entities]
    assert any(isinstance(a, RegisterEventHandler) for a in ld_f.entities)


@pytest.mark.parametrize("extra, want", [({}, []), ({"NO_JSP": ""}, []), ({"NO_JSP": "0"}, []),
                                         ({"NO_JSP": "1"}, ["joint_state_publisher:=false"]),
                                         ({"NO_JSP": "1", "CLEANER": "1"},
                                          ["joint_state_publisher:=false"])])
def test_start_no_jsp(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("joint_state_publisher:=")] == want


@pytest.mark.parametrize("value", ["yes", "true", "2", " 1", "false"])
def test_start_refuses_bad_no_jsp(tmp_path, value):
    run, args = _start_args(tmp_path, {"NO_JSP": value})
    assert run.returncode == 2 and "bad NO_JSP" in run.stdout and args is None
    assert "params ok" not in run.stdout


def test_no_motion_start_refuses_no_jsp(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", NO_JSP="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take NO_JSP" in run.stdout


@pytest.mark.parametrize("value", ["", "0"])
def test_no_motion_start_accepts_no_jsp_off(tmp_path, value):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", NO_JSP=value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert not any(a.startswith("joint_state_publisher") for a in argv)


# ---- bringup 관절 상태 돌리기(NO_JOINT_STATES): 기본 그대로, 1이면 bringup만 아무도 안 듣는 이름으로 낸다 ----
def _live_nodes(joint_states):
    from launch.actions import GroupAction
    from launch_ros.actions import Node
    _, inner, ctx = _bringup_group("false", joint_states)
    ctx.launch_configurations["namespace"] = ""
    rest = []
    for a in inner:
        if _on(a, ctx):
            rest.extend(a._GroupAction__actions if isinstance(a, GroupAction) else [a])
    return [(a, ctx) for a in rest if isinstance(a, Node) and _on(a, ctx)], ctx


def _remaps(node, ctx):
    return [(_s(ctx, a), _s(ctx, b)) for a, b in node._Node__remappings]


def test_launch_declares_bringup_joint_states_default_true():
    assert _declared_default("bringup_joint_states") == "true"


def test_ekf_takes_the_wheels_out_of_the_usual_names():
    # EKF를 켜면 원래 자리의 bringup은 안 뜬다(바퀴 TF와 EKF TF가 겹치지 않게)
    _need_launch()
    from launch.actions import GroupAction
    from launch_ros.actions import Node
    assert _declared_default("ekf") == "false"
    ld, inner, ctx = _bringup_group("false")
    ctx.launch_configurations["ekf"] = "true"
    nodes = [n for a in inner if isinstance(a, GroupAction) for n in a._GroupAction__actions
             if isinstance(n, Node) and _on(n, ctx)]
    assert sorted(_s(ctx, n.node_executable) for n in nodes) == ["battery_publisher", "robot_state_publisher"]
    groups = [a for a in ld.entities if isinstance(a, GroupAction) and a.condition is not None]
    assert len(groups) == 1 and _on(groups[0], ctx)
    # 제조사 launch를 그대로 쓰면 바퀴를 비킬 수 없으므로 EKF는 안 뜬다
    ctx.launch_configurations["joint_state_publisher"] = "true"
    assert not _on(groups[0], ctx)
    ctx.launch_configurations["joint_state_publisher"] = "false"
    ctx.launch_configurations["ekf"] = "false"
    assert not _on(groups[0], ctx)


def test_launch_joint_states_true_remaps_nothing():
    _need_launch()
    nodes, ctx = _live_nodes("true")
    assert len(nodes) == 3
    assert all(_remaps(n, ctx) == [] for n, _ in nodes)


def test_launch_joint_states_false_moves_only_the_bringup_topic():
    _need_launch()
    nodes, ctx = _live_nodes("false")
    assert len(nodes) == 3
    br = _node(nodes, "bringup")
    assert _remaps(br, ctx) == [("joint_states", "joint_states_unused")]
    # robot_state_publisher는 joint_states를 그대로 듣는다(받을 것이 없어 빈 tf를 내지 않는다)
    assert _remaps(_node(nodes, "robot_state_publisher"), ctx) == []
    # 이름 말고는 같은 bringup이다
    same, same_ctx = _live_nodes("true")
    assert _params(br, ctx) == _params(_node(same, "bringup"), same_ctx)
    assert _s(ctx, br.node_package) == "pinky_bringup"


@pytest.mark.parametrize("extra, want", [
    ({}, []), ({"NO_JSP": "1", "NO_JOINT_STATES": ""}, []), ({"NO_JSP": "1", "NO_JOINT_STATES": "0"}, []),
    ({"NO_JSP": "1", "NO_JOINT_STATES": "1"}, ["bringup_joint_states:=false"]),
    ({"NO_JSP": "1", "NO_JOINT_STATES": "1", "CLEANER": "1"}, ["bringup_joint_states:=false"])])
def test_start_no_joint_states(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("bringup_joint_states:=")] == want


@pytest.mark.parametrize("value", ["yes", "true", "2", " 1", "false"])
def test_start_refuses_bad_no_joint_states(tmp_path, value):
    run, args = _start_args(tmp_path, {"NO_JSP": "1", "NO_JOINT_STATES": value})
    assert run.returncode == 2 and "bad NO_JOINT_STATES" in run.stdout and args is None


def test_start_no_joint_states_needs_no_jsp(tmp_path):
    # jsp가 켜져 있으면 bringup은 제조사 launch 안에 있어 이름을 돌릴 수 없다
    run, args = _start_args(tmp_path, {"NO_JOINT_STATES": "1"})
    assert run.returncode == 2 and args is None
    assert "NO_JOINT_STATES=1 needs NO_JSP=1" in run.stdout


def test_no_motion_start_refuses_no_joint_states(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", NO_JOINT_STATES="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take NO_JOINT_STATES" in run.stdout


# ---- CPU 줄이기 스위치: POSE_RELAY · FSM_LEAN · WATCHDOG_CPP (모두 기본 끔) ----
LEAN = {"POSE_RELAY": "pose_relay:=true", "FSM_LEAN": "lean_timers:=true",
        "WATCHDOG_CPP": "watchdog_cpp:=true", "NAV_LEAN": "nav_lean:=true"}
LEAN_PACKAGES = {"POSE_RELAY": "pode_pose_relay", "WATCHDOG_CPP": "pode_cmd_watchdog"}
LEAN_PROGRAMS = {"pode_pose_relay": "pose_relay", "pode_cmd_watchdog": "cmd_watchdog"}


def _built(tmp_path, *packages, programs=True):
    """packages가 빌드된 대역 설치 경로. programs=False면 실행 파일만 없다(빌드가 덜 된 설치)."""
    prefix = tmp_path / "lean_prefix"
    for name in packages:
        (prefix / "share" / name).mkdir(parents=True)
        (prefix / "share" / name / "package.xml").write_text("<package/>\n")
        if programs:
            (prefix / "lib" / name).mkdir(parents=True)
            (prefix / "lib" / name / LEAN_PROGRAMS[name]).write_text("")
            (prefix / "lib" / name / LEAN_PROGRAMS[name]).chmod(0o755)
    return {"AMENT_PREFIX_PATH": str(prefix)}


def _lean_args(args):
    names = {a.split(":=")[0] for a in LEAN.values()}
    return [a for a in args if a.split(":=")[0] in names]


@pytest.mark.parametrize("value", [None, "", "0"])
def test_start_lean_switches_off_pass_nothing(tmp_path, value):
    run, args = _start_args(tmp_path, {} if value is None else {k: value for k in LEAN})
    assert run.returncode == 0, run.stdout + run.stderr
    assert _lean_args(args) == []


@pytest.mark.parametrize("name", LEAN)
def test_start_passes_each_lean_switch(tmp_path, name):
    # 그 스위치가 쓰는 패키지만 있으면 된다(FSM_LEAN은 새 패키지가 필요 없다)
    env = {**_built(tmp_path, *[p for k, p in LEAN_PACKAGES.items() if k == name]), name: "1"}
    run, args = _start_args(tmp_path, env)
    assert run.returncode == 0, run.stdout + run.stderr
    assert _lean_args(args) == [LEAN[name]]


def test_start_passes_all_lean_switches_with_the_demo_ones_and_the_cleaner(tmp_path):
    env = {**_built(tmp_path, *LEAN_PACKAGES.values()), **{k: "1" for k in LEAN},
           "NO_JSP": "1", "NO_JOINT_STATES": "1", "CLEANER": "1"}
    run, args = _start_args(tmp_path, env)
    assert run.returncode == 0, run.stdout + run.stderr
    assert sorted(_lean_args(args)) == sorted(LEAN.values())
    assert "follow_wall:=true" in args and "bringup_joint_states:=false" in args


@pytest.mark.parametrize("name", LEAN)
@pytest.mark.parametrize("value", ["yes", "true", "2", " 1"])
def test_start_refuses_bad_lean_switches(tmp_path, name, value):
    run, args = _start_args(tmp_path, {name: value})
    assert run.returncode == 2 and f"bad {name}" in run.stdout and args is None
    assert "params ok" not in run.stdout


@pytest.mark.parametrize("half_built", [False, True])
@pytest.mark.parametrize("name", LEAN_PACKAGES)
def test_start_lean_switches_need_their_package_built(tmp_path, name, half_built):
    built = _built(tmp_path, *([LEAN_PACKAGES[name]] if half_built else []), programs=False)
    run, args = _start_args(tmp_path, {name: "1", **built})
    assert run.returncode == 1 and args is None
    assert f"{name}=1 needs {LEAN_PACKAGES[name]}" in run.stdout, run.stdout + run.stderr


@pytest.mark.parametrize("name", LEAN)
def test_no_motion_start_refuses_lean_switches(tmp_path, name):
    run, argv = _no_motion_start(tmp_path, ["pode1"], **{"NO_MOTION": "1", name: "1"})
    assert run.returncode == 2 and argv == []
    assert f"NO_MOTION=1 does not take {name}" in run.stdout


def test_launch_lean_arguments_are_off_by_default():
    for name in ("pose_relay", "lean_timers", "watchdog_cpp", "nav_lean"):
        assert _declared_default(name) == "false"


# ---- 길 만들기 실패 재시도: PLAN_FAIL_RETRY=1 -> plan_fail_retry:=true (기본 끔, 운반 로봇만) ----
@pytest.mark.parametrize("extra, want", [({}, []), ({"PLAN_FAIL_RETRY": "0"}, []),
                                         ({"PLAN_FAIL_RETRY": "1"}, ["plan_fail_retry:=true"])])
def test_start_plan_fail_retry(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("plan_fail_retry:=")] == want


@pytest.mark.parametrize("extra, why", [
    ({"PLAN_FAIL_RETRY": "yes"}, "bad PLAN_FAIL_RETRY"),
    ({"PLAN_FAIL_RETRY": "1", "CLEANER": "1"}, "PLAN_FAIL_RETRY=1 does not take CLEANER=1")])
def test_start_refuses_plan_fail_retry(tmp_path, extra, why):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 2 and why in run.stdout and args is None


def test_no_motion_start_refuses_plan_fail_retry(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", PLAN_FAIL_RETRY="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take PLAN_FAIL_RETRY" in run.stdout


def test_launch_plan_fail_retry_is_off_by_default():
    assert _declared_default("plan_fail_retry") == "false"
    assert {"pose_relay", "nav_lean"} <= set(_constant("NAV2_ARGS"))


# ---- 금지 구역 탈출: KEEPOUT_ESCAPE=1 -> keepout_escape:=true (기본 끔, 운반 로봇만) ----
@pytest.mark.parametrize("extra, want", [({}, []), ({"KEEPOUT_ESCAPE": "0"}, []),
                                         ({"KEEPOUT_ESCAPE": "1"}, ["keepout_escape:=true"])])
def test_start_keepout_escape(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("keepout_escape:=")] == want


@pytest.mark.parametrize("extra, why", [
    ({"KEEPOUT_ESCAPE": "yes"}, "bad KEEPOUT_ESCAPE"),
    ({"KEEPOUT_ESCAPE": "1", "CLEANER": "1"}, "KEEPOUT_ESCAPE=1 does not take CLEANER=1")])
def test_start_refuses_keepout_escape(tmp_path, extra, why):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 2 and why in run.stdout and args is None


def test_no_motion_start_refuses_keepout_escape(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", KEEPOUT_ESCAPE="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take KEEPOUT_ESCAPE" in run.stdout


def test_launch_keepout_escape_is_off_by_default_and_reaches_nav2():
    assert _declared_default("keepout_escape") == "false"
    assert "keepout_escape" in _constant("NAV2_ARGS")


# ---- 마지막 자세 보내기: POSE_HOLD=1 -> hold_last_pose:=true (기본 끔, 청소 로봇도 받음) ----
@pytest.mark.parametrize("extra, want", [
    ({}, []), ({"POSE_HOLD": ""}, []), ({"POSE_HOLD": "0"}, []),
    ({"POSE_HOLD": "1"}, ["hold_last_pose:=true"]),
    ({"POSE_HOLD": "1", "CLEANER": "1"}, ["hold_last_pose:=true"])])
def test_start_pose_hold(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("hold_last_pose:=")] == want


def test_start_refuses_bad_pose_hold(tmp_path):
    run, args = _start_args(tmp_path, {"POSE_HOLD": "yes"})
    assert run.returncode == 2 and "bad POSE_HOLD" in run.stdout and args is None


def test_no_motion_start_refuses_pose_hold(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", POSE_HOLD="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take POSE_HOLD" in run.stdout


def test_launch_pose_hold_is_off_by_default_and_reaches_the_fsm():
    assert _declared_default("hold_last_pose") == "false"
    assert _fsm_given()["hold_last_pose"] == "false"
    assert _fsm_given(hold_last_pose="true")["hold_last_pose"] == "true"


# ---- 서 있는 동안 AMCL 다시 맞추기: AMCL_REFRESH=1 -> amcl_refresh:=true (기본 끔, 청소 로봇도 받음) ----
@pytest.mark.parametrize("extra, want", [
    ({}, []), ({"AMCL_REFRESH": ""}, []), ({"AMCL_REFRESH": "0"}, []),
    ({"AMCL_REFRESH": "1"}, ["amcl_refresh:=true"]),
    ({"AMCL_REFRESH": "1", "CLEANER": "1"}, ["amcl_refresh:=true"]),
    ({"AMCL_REFRESH": "1", "POSE_HOLD": "1"}, ["amcl_refresh:=true"])])
def test_start_amcl_refresh(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("amcl_refresh:=")] == want
    assert ("amcl refresh on" in run.stdout) == bool(want)


def test_start_refuses_bad_amcl_refresh(tmp_path):
    run, args = _start_args(tmp_path, {"AMCL_REFRESH": "yes"})
    assert run.returncode == 2 and "bad AMCL_REFRESH" in run.stdout and args is None


def test_no_motion_start_refuses_amcl_refresh(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", AMCL_REFRESH="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take AMCL_REFRESH" in run.stdout


def test_launch_amcl_refresh_is_off_by_default_and_reaches_the_fsm():
    assert _declared_default("amcl_refresh") == "false"
    assert _fsm_given()["amcl_refresh"] == "false"
    assert _fsm_given(amcl_refresh="true")["amcl_refresh"] == "true"


def _fsm_given(**kwargs):
    from launch.actions import IncludeLaunchDescription
    acts, ctx = _fsm_actions("false", **kwargs)
    inc = next(a for a in acts if isinstance(a, IncludeLaunchDescription))
    return {_s(ctx, k): _s(ctx, v) for k, v in inc.launch_arguments}


def test_launch_gives_the_fsm_the_relay_topic_only_when_on():
    assert _fsm_given()["pose_relay_topic"] == ""
    assert _fsm_given(pose_relay="true")["pose_relay_topic"] == "pose_relay"
    assert _fsm_given(lean_timers="true")["lean_timers"] == "true"


def test_fsm_works_in_a_launch_without_the_lean_arguments():
    # _fsm만 부르는 launch(PROBE_LAUNCH)는 새 인자를 선언하지 않는다: 끔과 같다
    given = _fsm_given(pose_relay=None, lean_timers=None)
    assert given["pose_relay_topic"] == "" and given["lean_timers"] == "false"


@pytest.mark.parametrize("cpp", ["false", "true"])
def test_launch_starts_exactly_one_watchdog(cpp):
    _need_launch()
    from launch.actions import ExecuteProcess
    from launch_ros.actions import Node
    ld, _, ctx = _bringup_group("false")
    ctx.launch_configurations["watchdog_cpp"] = cpp
    python = [a for a in ld.entities if isinstance(a, ExecuteProcess) and not isinstance(a, Node)
              and "cmd_watchdog.py" in " ".join(_s(ctx, c) for c in a.cmd)]
    native = [a for a in ld.entities if isinstance(a, Node)
              and _s(ctx, a.node_executable) == "cmd_watchdog"]
    assert (len(python), len(native)) == (1, 1)
    assert (_on(python[0], ctx), _on(native[0], ctx)) == (cpp == "false", cpp == "true")
    assert _s(ctx, native[0].node_package) == "pode_cmd_watchdog"
    # 두 판이 같은 토픽을 본다
    assert _s(ctx, python[0].cmd[-1]) == "/pode3/cmd_vel"
    assert [_s(ctx, a) for a in native[0]._Node__arguments] == ["/pode3/cmd_vel"]


def test_deploy_copies_the_lean_packages():
    assert {f"pode/{p}" for p in LEAN_PACKAGES.values()} <= set(_deploy_packages())


# ---- stop.sh: TERM에 안 끝나는 것 정리 ----
def _stubborn_group(tmp_path, *names):
    """launch는 TERM에 끝나고 names는 TERM을 무시하는 그룹. names의 pid 목록을 준다."""
    shutil.copy(KIT / "stop.sh", tmp_path)
    (tmp_path / "logs").mkdir()
    deaf = "import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(90)"
    (tmp_path / "group.sh").write_text(
        "".join(f"{sys.executable} -c '{deaf}' {n} &\necho $! >> {tmp_path}/pids\n" for n in names)
        + f"exec {sys.executable} -c 'import time; time.sleep(90)' real_pode.launch.py\n")
    pid = int(subprocess.run(
        ["bash", "-c", f"setsid bash {tmp_path}/group.sh > /dev/null 2>&1 & echo $!"],
        capture_output=True, text=True, check=True).stdout)
    (tmp_path / "logs" / "launch.pid").write_text(str(pid))
    time.sleep(1.0)
    return [int(p) for p in (tmp_path / "pids").read_text().split()]


def _run_stop(tmp_path):
    return subprocess.run(["bash", str(tmp_path / "stop.sh")], capture_output=True, text=True,
                          timeout=60)


def _kill_all(pids):
    for pid in pids:
        if _alive(pid):
            os.kill(pid, 9)


def test_stop_ends_processes_that_ignore_term(tmp_path):
    # composition 끔 스택에서 plan_keep · map_server_fine이 TERM 뒤에도 남았다
    pids = _stubborn_group(tmp_path, "plan_keep", "map_server")
    try:
        run = _run_stop(tmp_path)
        assert run.returncode == 0, run.stdout + run.stderr
        assert "killed" in run.stdout and "plan_keep" in run.stdout
        assert not any(_alive(p) for p in pids)
    finally:
        _kill_all(pids)


def test_stop_never_kills_anything_while_the_motor_driver_is_alive(tmp_path):
    # 바퀴를 모는 bringup이 남았으면 강제로 끝내지 않고(감시 노드도) 실패로 알린다
    pids = _stubborn_group(tmp_path, "/opt/ws/lib/pinky_bringup/bringup", "cmd_watchdog")
    try:
        run = _run_stop(tmp_path)
        assert run.returncode == 1 and "still alive" in run.stdout, run.stdout + run.stderr
        assert all(_alive(p) for p in pids)
    finally:
        _kill_all(pids)


# ---- 비상정지(contract 1.10): ESTOP_REQUIRED=1 -> estop_required:=true (기본 끔, 움직임 없는 시작도 받음) ----
@pytest.mark.parametrize("extra, want", [
    ({}, []), ({"ESTOP_REQUIRED": ""}, []), ({"ESTOP_REQUIRED": "0"}, []),
    ({"ESTOP_REQUIRED": "1"}, ["estop_required:=true"]),
    ({"ESTOP_REQUIRED": "1", "CLEANER": "1"}, ["estop_required:=true"])])
def test_start_estop_required(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("estop_required:=")] == want


@pytest.mark.parametrize("other, arg", [("IMU_REC", "imu_rec:=true"),
                                        ("POSE_HOLD", "hold_last_pose:=true")])
def test_other_switches_do_not_turn_the_estop_on(tmp_path, other, arg):
    run, args = _start_args(tmp_path, {**_imu_built(tmp_path), other: "1"})
    assert run.returncode == 0, run.stdout + run.stderr
    assert arg in args and not [a for a in args if a.startswith("estop_required:=")]


def test_start_refuses_bad_estop_required(tmp_path):
    run, args = _start_args(tmp_path, {"ESTOP_REQUIRED": "yes"})
    assert run.returncode == 2 and "bad ESTOP_REQUIRED" in run.stdout and args is None


@pytest.mark.parametrize("value, want", [("", "false"), ("0", "false"), ("1", "true")])
def test_no_motion_start_hands_the_estop_over(tmp_path, value, want):
    run, argv = _no_motion_start(tmp_path, ["pode1", "1.0", "0.5", "0"], NO_MOTION="1",
                                 ESTOP_REQUIRED=value)
    assert run.returncode == 0, run.stdout + run.stderr
    assert argv == _no_motion_argv("pode1", "1.0", "0.5", "0", estop=want)


def test_launch_estop_is_off_by_default_and_reaches_the_fsm():
    assert _declared_default("estop_required") == "false"
    assert _fsm_given()["estop_required"] == "false"
    assert _fsm_given(estop_required="true")["estop_required"] == "true"


# ---- IMU 녹화: IMU_REC=1 -> imu_rec:=true (기본 끔, 녹화만, 없어도 판을 막지 않는다) ----
def _imu_built(tmp_path):
    program = tmp_path / "imu_prefix" / "lib" / "pinky_imu_bno055" / "main_node"
    program.parent.mkdir(parents=True)
    program.write_text("")
    program.chmod(0o755)
    return {"AMENT_PREFIX_PATH": str(tmp_path / "imu_prefix")}


def _imu_args(args):
    return [a for a in args if a.startswith("imu_rec:=")]


@pytest.mark.parametrize("extra, want", [({}, []), ({"IMU_REC": ""}, []), ({"IMU_REC": "0"}, []),
                                         ({"IMU_REC": "1"}, ["imu_rec:=true"]),
                                         ({"IMU_REC": "1", "CLEANER": "1"}, ["imu_rec:=true"])])
def test_start_imu_rec(tmp_path, extra, want):
    run, args = _start_args(tmp_path, {**_imu_built(tmp_path), **extra})
    assert run.returncode == 0, run.stdout + run.stderr
    assert _imu_args(args) == want
    assert ("imu rec on" in run.stdout) == bool(want)


@pytest.mark.parametrize("value", ["yes", "true", "2", " 1"])
def test_start_refuses_bad_imu_rec(tmp_path, value):
    run, args = _start_args(tmp_path, {"IMU_REC": value})
    assert run.returncode == 2 and "bad IMU_REC" in run.stdout and args is None


def test_start_without_the_imu_node_starts_without_imu_and_says_why(tmp_path):
    run, args = _start_args(tmp_path, {"IMU_REC": "1", "AMENT_PREFIX_PATH": "/nonexistent"})
    assert run.returncode == 0, run.stdout + run.stderr
    assert "namespace:=pode1" in args and _imu_args(args) == []
    assert "imu rec off on this robot: pinky_imu_bno055 is not installed" in run.stdout


@pytest.mark.parametrize("said, want", [("no 노드는 돌지만 imu_raw가 안 나옴", []),
                                        ("ok 29.2 Hz (/pode1/imu_raw)", ["imu_rec:=true"])])
def test_start_follows_the_imu_check(tmp_path, monkeypatch, said, want):
    copy = shutil.copy

    def copy_and_note(src, dst):  # 키트 폴더가 생길 때 점검 결과를 함께 둔다
        (Path(dst) / "logs").mkdir(exist_ok=True)
        (Path(dst) / "logs" / "imu_check.txt").write_text(said + "\n")
        return copy(src, dst)

    monkeypatch.setattr(shutil, "copy", copy_and_note)
    run, args = _start_args(tmp_path, {"IMU_REC": "1", **_imu_built(tmp_path)})
    assert run.returncode == 0, run.stdout + run.stderr
    assert _imu_args(args) == want
    assert ("imu rec off on this robot: imu_check.sh said: 노드는" in run.stdout) == (not want)


def test_no_motion_start_refuses_imu_rec(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", IMU_REC="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take IMU_REC" in run.stdout


def _substituted(subs):
    return "".join(s.text for s in subs)


def test_launch_imu_is_off_by_default_and_its_exit_does_not_stop_the_robot():
    from types import SimpleNamespace
    assert _declared_default("imu_rec") == "false"
    from launch.actions import RegisterEventHandler
    from launch.events.process import ProcessExited
    ld, _, _ = _bringup_group("true")
    nodes = [a for a in ld.entities if hasattr(a, "node_package")]
    [imu] = [a for a in nodes if a.node_package == "pinky_imu_bno055"]
    assert imu.node_executable == "main_node"
    others = [a for a in nodes if a is not imu]
    handler = [a for a in ld.entities if isinstance(a, RegisterEventHandler)][-1].event_handler

    def stops(action):
        return handler.matches(ProcessExited(
            action=action, name="x", cmd=[], cwd=None, env=None, pid=1, returncode=1))

    assert not stops(imu)
    assert others and all(stops(a) for a in others) and stops(SimpleNamespace())
    # launch가 스스로 내릴 때 버티는 IMU 노드를 2 s 안에 끝낸다(기본 5 + 5 s)
    waits = [_substituted(getattr(imu, f"_ExecuteLocal__{n}_timeout")) for n in ("sigterm", "sigkill")]
    assert waits == ["1", "1"]
    # 녹화만: 주행 쪽 launch에 넘기지 않는다
    assert "imu_rec" not in _constant("NAV2_ARGS") and "imu_rec" not in _constant("FSM_ARGS")


def test_a_stubborn_imu_node_does_not_hold_the_stop(tmp_path):
    pids = _stubborn_group(tmp_path, "/opt/lib/pinky_imu_bno055/main_node")
    try:
        t0 = time.monotonic()
        run = _run_stop(tmp_path)
        assert run.returncode == 0 and "stopped" in run.stdout, run.stdout + run.stderr
        assert time.monotonic() - t0 < 6.0 and not any(_alive(p) for p in pids)
    finally:
        _kill_all(pids)


def test_only_the_imu_node_is_ended_early(tmp_path):
    pids = _stubborn_group(tmp_path, "/opt/lib/pinky_imu_bno055/main_node", "plan_keep")
    try:
        t0 = time.monotonic()
        run = _run_stop(tmp_path)
        assert run.returncode == 0 and time.monotonic() - t0 > 18.0  # 다른 노드는 전처럼 20 s를 준다
        assert "plan_keep" in run.stdout and "main_node" not in run.stdout
    finally:
        _kill_all(pids)


# ---- 비전 연결: VISION_LINK=1 -> vision_link:=true (기본 끔, 청소 로봇도 받음) ----
@pytest.mark.parametrize("extra, want", [
    ({}, []), ({"VISION_LINK": ""}, []), ({"VISION_LINK": "0"}, []),
    ({"VISION_LINK": "1"}, ["vision_link:=true"]),
    ({"VISION_LINK": "1", "CLEANER": "1"}, ["vision_link:=true"])])
def test_start_vision_link(tmp_path, extra, want):
    (tmp_path / "ros" / "share" / "vision_msgs").mkdir(parents=True)
    run, args = _start_args(tmp_path, {**extra, "AMENT_PREFIX_PATH": str(tmp_path / "ros")})
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("vision_link:=")] == want


def test_start_refuses_bad_vision_link(tmp_path):
    run, args = _start_args(tmp_path, {"VISION_LINK": "yes"})
    assert run.returncode == 2 and "bad VISION_LINK" in run.stdout and args is None


def test_start_vision_link_needs_vision_msgs(tmp_path):
    run, args = _start_args(tmp_path, {"VISION_LINK": "1", "AMENT_PREFIX_PATH": "/nonexistent"})
    assert run.returncode == 1 and args is None
    assert "VISION_LINK=1 needs ros-jazzy-vision-msgs" in run.stdout


def test_no_motion_start_refuses_vision_link(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", VISION_LINK="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take VISION_LINK" in run.stdout


def test_launch_vision_link_is_off_by_default_and_reaches_the_fsm():
    assert _declared_default("vision_link") == "false"
    assert _fsm_given()["vision_link"] == "false"
    assert _fsm_given(vision_link="true")["vision_link"] == "true"


# ---- 에이전트 곧은 이동의 충돌 검사: AGENT_GUARD=1 -> agent_guard:=true (기본 끔, 운반 로봇만) ----
@pytest.mark.parametrize("extra, want", [({}, []), ({"AGENT_GUARD": ""}, []), ({"AGENT_GUARD": "0"}, []),
                                         ({"AGENT_GUARD": "1"}, ["agent_guard:=true"])])
def test_start_agent_guard(tmp_path, extra, want):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("agent_guard:=")] == want


@pytest.mark.parametrize("extra, why", [
    ({"AGENT_GUARD": "yes"}, "bad AGENT_GUARD"),
    ({"AGENT_GUARD": "1", "CLEANER": "1"}, "AGENT_GUARD=1 does not take CLEANER=1")])
def test_start_refuses_agent_guard(tmp_path, extra, why):
    run, args = _start_args(tmp_path, extra)
    assert run.returncode == 2 and why in run.stdout and args is None


def test_no_motion_start_refuses_agent_guard(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", AGENT_GUARD="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take AGENT_GUARD" in run.stdout


def test_launch_agent_guard_is_off_by_default_and_one_switch_turns_both_sides_on():
    assert _declared_default("agent_guard") == "false"
    assert "agent_guard" in _constant("NAV2_ARGS")
    assert _fsm_given()["guarded_controller_id"] == ""
    assert _fsm_given(agent_guard="true")["guarded_controller_id"] == "FollowPathGuarded"


# ---- 에이전트 움직임의 충돌 검사 바꾸기: AGENT_TOUCH=1 -> agent_touch:=true (기본 끔, AGENT_GUARD=1과 함께만) ----
TOUCH_LIBS = ("lib/libpode_touch_guard_controller.so", "lib/libpode_touch_guard_behavior.so")
TOUCH_LAUNCHES = {"share/pode_fsm/launch/pode_fsm.launch.py": "guarded_backup_action",
                  "share/pode_nav_config/launch/nav2.launch.py": "agent_touch"}


def _touch_prefix(tmp_path, *missing, name="touch"):
    """pode_touch_guard와 그것을 아는 pode_fsm · pode_nav_config가 빌드된 설치 폴더 대역(missing은 뺀다)."""
    prefix = tmp_path / name
    for pkg in ("pode_touch_guard", "pode_fsm", "pode_nav_config"):
        (prefix / "share" / pkg).mkdir(parents=True)
        (prefix / "share" / pkg / "package.xml").write_text("<package/>")
    for rel, text in {**dict.fromkeys(TOUCH_LIBS, "x"), **TOUCH_LAUNCHES}.items():
        (prefix / rel).parent.mkdir(parents=True, exist_ok=True)
        if rel not in missing:
            (prefix / rel).write_text(text)  # 진짜 .so처럼 실행 권한이 없다
    return {"AMENT_PREFIX_PATH": f"/nonexistent:{prefix}"}


@pytest.mark.parametrize("extra, want", [
    ({}, []), ({"AGENT_TOUCH": ""}, []), ({"AGENT_TOUCH": "0"}, []), ({"AGENT_GUARD": "1"}, []),
    ({"AGENT_GUARD": "1", "AGENT_TOUCH": "0"}, []),
    ({"AGENT_GUARD": "1", "AGENT_TOUCH": "1"}, ["agent_touch:=true"])])
def test_start_agent_touch(tmp_path, extra, want):
    run, args = _start_args(tmp_path, {**_touch_prefix(tmp_path), **extra})
    assert run.returncode == 0, run.stdout + run.stderr
    assert [a for a in args if a.startswith("agent_touch:=")] == want


@pytest.mark.parametrize("extra, why", [
    ({"AGENT_GUARD": "1", "AGENT_TOUCH": "yes"}, "bad AGENT_TOUCH"),
    ({"AGENT_TOUCH": "1"}, "AGENT_TOUCH=1 needs AGENT_GUARD=1"),
    ({"AGENT_TOUCH": "1", "AGENT_GUARD": "0"}, "AGENT_TOUCH=1 needs AGENT_GUARD=1"),
    ({"AGENT_TOUCH": "1", "CLEANER": "1"}, "AGENT_TOUCH=1 does not take CLEANER=1")])
def test_start_refuses_agent_touch(tmp_path, extra, why):
    run, args = _start_args(tmp_path, {**_touch_prefix(tmp_path), **extra})
    assert run.returncode == 2 and why in run.stdout and args is None


@pytest.mark.parametrize("missing", [*TOUCH_LIBS, *TOUCH_LAUNCHES])
def test_start_agent_touch_needs_the_built_packages(tmp_path, missing):
    # 플러그인이 없으면 controller_server가 안 뜨고, 옛 pode_fsm은 AGENT_BACK을 앞으로 가는 이동으로 받는다
    run, args = _start_args(tmp_path, {**_touch_prefix(tmp_path, missing), "AGENT_GUARD": "1", "AGENT_TOUCH": "1"})
    assert run.returncode == 1 and args is None
    pkg = "pode_touch_guard" if missing in TOUCH_LIBS else missing.split("/")[1]
    assert f"AGENT_TOUCH=1 needs {pkg} built" in run.stdout


@pytest.mark.parametrize("stale", [*TOUCH_LIBS, *TOUCH_LAUNCHES])
@pytest.mark.parametrize("stale_first, code", [(True, 1), (False, 0)])
def test_start_agent_touch_looks_at_the_package_that_will_run(tmp_path, stale, stale_first, code):
    """설치 폴더가 겹쳐 있으면 ROS는 앞의 것을 띄운다. 뒤에 새것이 있어도 앞의 것이 옛것이면 뜨지 않는다."""
    old = _touch_prefix(tmp_path, stale, name="old")["AMENT_PREFIX_PATH"]
    new = _touch_prefix(tmp_path, name="new")["AMENT_PREFIX_PATH"]
    path = f"{old}:{new}" if stale_first else f"{new}:{old}"
    run, _ = _start_args(tmp_path, {"AMENT_PREFIX_PATH": path, "AGENT_GUARD": "1", "AGENT_TOUCH": "1"})
    assert run.returncode == code, run.stdout + run.stderr


def test_start_without_agent_touch_does_not_need_the_package(tmp_path):
    run, args = _start_args(tmp_path, {"AGENT_GUARD": "1", "AMENT_PREFIX_PATH": "/nonexistent"})
    assert run.returncode == 0 and "agent_guard:=true" in args


def test_no_motion_start_refuses_agent_touch(tmp_path):
    run, argv = _no_motion_start(tmp_path, ["pode1"], NO_MOTION="1", AGENT_TOUCH="1")
    assert run.returncode == 2 and argv == []
    assert "NO_MOTION=1 does not take AGENT_TOUCH" in run.stdout


def test_launch_agent_touch_is_off_by_default_and_one_switch_turns_both_sides_on():
    assert _declared_default("agent_touch") == "false"
    assert "agent_touch" in _constant("NAV2_ARGS")
    guard, both = _fsm_given(agent_guard="true"), _fsm_given(agent_guard="true", agent_touch="true")
    # 끄면 pode_fsm이 받는 인자가 하나도 늘지 않는다
    assert guard == _fsm_given(agent_guard="true", agent_touch="false")
    assert both == {**guard, "guarded_backup_action": "backup_guarded",
                    "guarded_reverse_controller_id": "FollowPathReverseGuarded"}
