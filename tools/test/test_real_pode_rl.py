"""실물 RL 선택(make_params.py --rl-policy, start.sh RL_POLICY, deploy.sh WITH_RL)을 ROS 없이 본다."""
import copy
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
SIM_RL = ROOT / "sim" / "fleet_gz_sim" / "nav_overrides" / "follow_path_rl_demohistsym.yaml"
POLICIES = ROOT / "pode" / "pode_rl_controller" / "policies"
RL_NAMES = ("FollowPathRL", "FollowPathRLAlone")

sys.path.insert(0, str(KIT))

needs_bash = pytest.mark.skipif(os.name == "nt", reason="bash 스크립트 실행은 Linux(WSL)에서 본다")


def _mp():
    import make_params
    return make_params


def _load(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def _ctl(data):
    return data["controller_server"]["ros__parameters"]


def test_default_cli_has_no_rl(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path / "p")], capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    assert "rl controllers" not in run.stdout
    ctl = _ctl(_load(tmp_path / "p" / "nav2_params.yaml"))
    assert not set(RL_NAMES) & set(ctl) and not set(RL_NAMES) & set(ctl["controller_plugins"])


# ---- --rl-policy: 시뮬 파일의 두 블록, policy만 바뀜 ----
def _policies():
    return sorted(p.name for p in POLICIES.iterdir() if p.is_dir())


@pytest.mark.parametrize("policy", _policies())
def test_rl_output_is_the_sim_blocks_with_the_policy(tmp_path, policy):
    mp = _mp()
    mp.write_params(0.12, tmp_path / "d")
    mp.write_params(0.12, tmp_path / "r", rl_policy=policy)
    default, rl, sim = (_load(tmp_path / "d" / "nav2_params.yaml"),
                        _load(tmp_path / "r" / "nav2_params.yaml"), _load(SIM_RL))
    plugins = _ctl(rl)["controller_plugins"]
    assert plugins == _ctl(default)["controller_plugins"] + list(RL_NAMES)
    assert tuple(plugins[-2:]) == RL_NAMES and "FollowPathMPPI" not in plugins
    for name in RL_NAMES:
        want = copy.deepcopy(_ctl(sim)[name])
        want["policy"] = policy
        assert _ctl(rl)[name] == want
    # 그 밖에는 기본 출력과 같다(avoidance 사본 포함)
    rest = copy.deepcopy(rl)
    for name in RL_NAMES:
        del _ctl(rest)[name]
    _ctl(rest)["controller_plugins"] = _ctl(default)["controller_plugins"]
    assert rest == default
    assert ((tmp_path / "r" / "avoidance.yaml").read_bytes()
            == (tmp_path / "d" / "avoidance.yaml").read_bytes())


def test_rl_text_only_adds_lines_and_changes_the_plugin_line(tmp_path):
    mp = _mp()
    mp.write_params(0.12, tmp_path / "d")
    mp.write_params(0.12, tmp_path / "r", rl_policy="store_arena_demohistsym")
    old = (tmp_path / "d" / "nav2_params.yaml").read_text(encoding="utf-8").splitlines()
    new = (tmp_path / "r" / "nav2_params.yaml").read_text(encoding="utf-8").splitlines()
    at = next(i for i, line in enumerate(old) if line.startswith("    controller_plugins:"))
    added = len(new) - len(old)
    assert added > 0
    assert new[:at] == old[:at] and new[at + 1 + added:] == old[at + 1:]


def test_rl_follows_the_sim_file_values(tmp_path):
    # 시뮬 파일 값을 바꾸면 실물 사본도 따라간다(출처는 하나)
    src = tmp_path / "follow_path_rl_demohistsym.yaml"
    src.write_text(SIM_RL.read_text(encoding="utf-8").replace("scan_timeout: 0.5",
                                                              "scan_timeout: 0.7"),
                   encoding="utf-8")
    _mp().write_params(0.12, tmp_path / "r", rl_policy="store_arena_demohistsym", rl_src=src)
    ctl = _ctl(_load(tmp_path / "r" / "nav2_params.yaml"))
    assert all(ctl[name]["scan_timeout"] == 0.7 for name in RL_NAMES)


def test_rl_cli(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path / "p"), "--rl-policy", "store_arena_demohistsym"],
                         capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    assert "policy store_arena_demohistsym" in run.stdout and "WARNING" not in run.stdout
    ctl = _ctl(_load(tmp_path / "p" / "nav2_params.yaml"))
    assert ctl["FollowPathRL"]["policy"] == "store_arena_demohistsym"
    # 쓰는 controller 이름은 행동 트리가 정한다: 사본은 RPP용 블록을 그대로 둔다
    assert "FollowPathGoal" in ctl["controller_plugins"]


def test_rl_cli_warns_that_speed_does_not_cap_rl(tmp_path):
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.06",
                          "--out", str(tmp_path / "p"), "--rl-policy", "store_arena_demohistsym"],
                         capture_output=True, text=True)
    assert run.returncode == 0, run.stderr
    assert "WARNING rl controllers ignore --speed" in run.stdout


@pytest.mark.parametrize("name", ["nope", "", "../store_arena_demohistsym", "store_arena_demohistsym/",
                                  "/abs/store_arena_demohistsym", "store arena", "store_arena_demohistsym;ls"])
def test_rl_bad_policy_name_writes_nothing(tmp_path, name):
    with pytest.raises(ValueError):
        _mp().write_params(0.12, tmp_path / "o", rl_policy=name)
    assert not (tmp_path / "o").exists()
    run = subprocess.run([sys.executable, str(KIT / "make_params.py"), "--speed", "0.12",
                          "--out", str(tmp_path / "c"), "--rl-policy", name],
                         capture_output=True, text=True)
    assert run.returncode == 2 and "rl policy" in run.stderr
    assert not (tmp_path / "c").exists()


@pytest.mark.parametrize("missing", ["policy.onnx", "policy_spec.json"])
def test_rl_policy_folder_without_a_file_writes_nothing(tmp_path, missing):
    folder = tmp_path / "policies" / "half"
    folder.mkdir(parents=True)
    for name in ("policy.onnx", "policy_spec.json"):
        if name != missing:
            (folder / name).write_bytes(b"x")
    with pytest.raises(FileNotFoundError, match=missing):
        _mp().write_params(0.12, tmp_path / "o", rl_policy="half",
                           policies_dir=tmp_path / "policies")
    assert not (tmp_path / "o").exists()


def test_rl_unknown_name_lists_the_known_ones(tmp_path):
    with pytest.raises(ValueError, match="store_arena_demohistsym"):
        _mp().write_params(0.12, tmp_path / "o", rl_policy="store_arena_nope")


# ---- 스크립트 실행(대역 ssh, rsync, ros2, make_params) ----
def _fake_bin(tmp_path, scripts):
    fake = tmp_path / "bin"
    fake.mkdir(exist_ok=True)
    for name, body in scripts.items():
        (fake / name).write_text("#!/bin/bash\n" + body)
        (fake / name).chmod(0o755)
    return fake


def _deploy(tmp_path, ort_ok, shim_ok=True, **extra):
    calls = tmp_path / "calls"
    ort, shim = ("0" if ort_ok else "1"), ("0" if shim_ok else "1")
    fake = _fake_bin(tmp_path, {
        "ssh": f'printf "ssh %s\\n" "$*" >> "{calls}"\n'
               f'case "$*" in *onnxruntime_vendor*) exit {ort} ;;'
               f' *rotation_shim*) exit {shim} ;; esac\nexit 0\n',
        "rsync": f'printf "rsync %s\\n" "$*" >> "{calls}"\n',
    })
    env = {k: v for k, v in os.environ.items() if k not in ("WITH_RL", "TMPDIR")}
    env.update(PATH=f"{fake}:{os.environ['PATH']}", **extra)
    run = subprocess.run(["bash", str(KIT / "deploy.sh"), "pinky@robot"], env=env,
                         capture_output=True, text=True, timeout=120)
    return run, calls.read_text().splitlines() if calls.exists() else []


@needs_bash
@pytest.mark.parametrize("extra", [{}, {"WITH_RL": "0"}, {"WITH_RL": ""}])
def test_deploy_default_touches_no_rl(tmp_path, extra):
    run, calls = _deploy(tmp_path, ort_ok=False, **extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert not [c for c in calls if "pode_rl_controller" in c or "nav_overrides" in c
                or "onnxruntime" in c or "colcon build" in c]
    # 읽기 하나(~/ifp_* 묶음), 폴더 만들기, 기본 패키지와 키트 복사뿐이다
    text = (KIT / "deploy.sh").read_text(encoding="utf-8")
    packages = re.search(r"^packages=\(([^)]*)\)", text, re.M).group(1).split()
    assert [c.split()[0] for c in calls] == ["ssh", "ssh"] + ["rsync"] * (len(packages) + 1)


@needs_bash
def test_deploy_rl_without_onnxruntime_changes_nothing(tmp_path):
    run, calls = _deploy(tmp_path, ort_ok=False, WITH_RL="1")
    assert run.returncode == 1
    assert "sudo apt install ros-jazzy-onnxruntime-vendor" in run.stdout
    assert len(calls) == 1 and "onnxruntime_vendor" in calls[0]


@needs_bash
def test_deploy_rl_without_rotation_shim_changes_nothing(tmp_path):
    run, calls = _deploy(tmp_path, ort_ok=True, shim_ok=False, WITH_RL="1")
    assert run.returncode == 1
    assert "ros-jazzy-nav2-rotation-shim-controller" in run.stdout
    assert len(calls) == 2 and "rotation_shim" in calls[1]


@needs_bash
def test_deploy_rl_ships_and_builds_the_package(tmp_path):
    run, calls = _deploy(tmp_path, ort_ok=True, WITH_RL="1")
    assert run.returncode == 0, run.stdout + run.stderr
    assert "onnxruntime_vendor" in calls[0]
    rsyncs = [c for c in calls if c.startswith("rsync")]
    assert any("pode/pode_rl_controller/ pinky@robot:~/nav2fleet_ws/src/pode/pode_rl_controller/"
               in c for c in rsyncs)
    assert any(c.endswith("pinky@robot:~/nav2fleet_ws/src/sim/fleet_gz_sim/nav_overrides/"
                          "follow_path_rl_demohistsym.yaml") for c in rsyncs)
    build = [c for c in calls if "colcon build" in c]
    # 새 폴더에는 기대는 패키지가 없어 up-to여야 한다(12-24)
    assert len(build) == 1 and "--packages-up-to pode_rl_controller" in build[0]


@needs_bash
def test_deploy_refuses_bad_with_rl(tmp_path):
    run, calls = _deploy(tmp_path, ort_ok=True, WITH_RL="yes")
    assert run.returncode == 2 and "bad WITH_RL" in run.stdout and calls == []


def _start(tmp_path, args=("pode1", "0.12", "0.10", "1.5708"), rl_built=True, **extra):
    """start.sh는 진짜, make_params와 ros2는 받은 인자를 적는 대역."""
    kit = tmp_path / "kit"
    kit.mkdir()
    for name in ("start.sh", "lidar_free.sh"):
        shutil.copy(KIT / name, kit)
    (kit / "env.sh").write_text("return 0\n")
    mp_args, ros_args = tmp_path / "mp.args", tmp_path / "ros2.args"
    (kit / "make_params.py").write_text(
        f"import sys\nopen({str(mp_args)!r}, 'w').write('\\n'.join(sys.argv[1:]))\n")
    fake = _fake_bin(tmp_path, {"ros2": f'printf "%s\\n" "$@" > "{ros_args}"\n'})
    # 깔린 패키지 대역: 기본으로 켜진 트레이 거르개와 RL 플러그인
    lib = tmp_path / "prefix" / "lib"
    (lib / "pode_tray_filter").mkdir(parents=True)
    (lib / "pode_tray_filter" / "tray_filter").write_text("")
    (lib / "pode_tray_filter" / "tray_filter").chmod(0o755)
    if rl_built:
        (lib / "libpode_rl_controller.so").write_text("")
    env = {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path),
           "AMENT_PREFIX_PATH": str(lib.parent), **extra}
    run = subprocess.run(["bash", str(kit / "start.sh"), *args],
                         env=env, capture_output=True, text=True, timeout=30)
    for _ in range(50 if run.returncode == 0 else 1):
        if ros_args.exists() and ros_args.read_text().strip():
            break
        time.sleep(0.1)
    return run, *(p.read_text().splitlines() if p.exists() else None for p in (mp_args, ros_args))


PARAMS = ["--speed", "0.12", "--out", "params"]
LAUNCH = ["launch", "./real_pode.launch.py", "namespace:=pode1", "initial_x:=0.12",
          "initial_y:=0.10", "initial_yaw:=1.5708", "plan_keep:=true"]


@needs_bash
@pytest.mark.parametrize("extra", [{}, {"RL_POLICY": ""}])
def test_start_default_passes_no_rl(tmp_path, extra):
    run, mp_args, ros_args = _start(tmp_path, rl_built=False, **extra)
    assert run.returncode == 0, run.stdout + run.stderr
    assert mp_args == PARAMS and ros_args == LAUNCH
    assert "rl policy" not in run.stdout


@needs_bash
def test_start_rl_policy_passes_the_name_and_info_log(tmp_path):
    run, mp_args, ros_args = _start(tmp_path, RL_POLICY="store_arena_demohistsym")
    assert run.returncode == 0, run.stdout + run.stderr
    assert mp_args == [*PARAMS, "--rl-policy", "store_arena_demohistsym"]
    assert ros_args == [*LAUNCH, "log_level:=info"]
    assert "rl policy store_arena_demohistsym" in run.stdout


@needs_bash
def test_start_rl_policy_needs_the_built_plugin(tmp_path):
    run, _, ros_args = _start(tmp_path, rl_built=False, RL_POLICY="store_arena_demohistsym")
    assert run.returncode == 1 and ros_args is None
    assert "needs pode_rl_controller built" in run.stdout


# ---- 시험 controller는 한 번에 하나: 시작 메시지와 실제 기본 controller가 어긋난다 ----
@needs_bash
@pytest.mark.parametrize("other", [{"MPPI": "1"}, {"NAV_CTL": "a3g"}, {"NAV_CTL": "tb"}])
def test_start_rl_policy_rejects_another_test_controller(tmp_path, other):
    run, mp_args, ros_args = _start(tmp_path, RL_POLICY="store_arena_demohistsym", **other)
    assert run.returncode == 2, run.stdout + run.stderr
    assert "does not take RL_POLICY" in run.stdout
    assert mp_args is None and ros_args is None


@needs_bash
def test_no_motion_refuses_rl_policy(tmp_path):
    run, _, ros_args = _start(tmp_path, args=("pode1",), NO_MOTION="1",
                              RL_POLICY="store_arena_demohistsym")
    assert run.returncode == 2 and ros_args is None
    assert "RL_POLICY" in run.stdout


@pytest.mark.parametrize("nav_ctl", ["a3g", "tb"])
def test_make_params_refuses_rl_with_a_demo_block(tmp_path, nav_ctl):
    with pytest.raises(ValueError, match="does not take --rl-policy"):
        _mp().write_params(0.12, tmp_path / "o", nav_ctl=nav_ctl,
                           rl_policy="store_arena_demohistsym")
    assert not (tmp_path / "o").exists()
