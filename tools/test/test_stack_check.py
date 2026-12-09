"""로봇 스택 확인(stack_check.sh): 가짜 ps · kill로 pid 파일 없이도 우리 launch 그룹을 찾고 내리는지 본다."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "tools" / "real_pode" / "stack_check.sh"
BASH = shutil.which("bash") or "bash"

OUR = [
    "4242  4242 Sl   600 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch ./real_pode.launch.py namespace:=pode2"
    " initial_x:=0.12 initial_y:=0.10 initial_yaw:=1.5708",
    "4250  4242 Sl   598 /opt/ros/jazzy/lib/rclcpp_components/component_container_isolated --ros-args -r __ns:=/pode2",
    "4260  4242 Sl   598 /usr/bin/python3 /home/pinky/nav2fleet_ws/install/pode_fsm/lib/pode_fsm/pode_fsm_node",
]
BAG = ["5100  5100 Sl   590 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record -o bags/1209_fw_off1 -s mcap"]
TEAM = [
    "7000  7000 Sl  3600 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch pinky_bringup bringup_robot.launch.xml",
    "7010  7000 Sl  3600 /home/pinky/pinky_pro/install/pinky_bringup/lib/pinky_bringup/pinky_bringup_node",
]
DAEMON = ["800   800 Sl  9000 /usr/bin/python3 /opt/ros/jazzy/lib/python3.12/site-packages/ros2cli/daemon/_ros2_daemon"
          " --rmw-implementation rmw_fastrtps_cpp --ros-domain-id 6"]
SSHD = ["900   900 Ss    10 sshd: pinky@notty", "901   901 Ss     1 bash -s check"]

# ps 대역: killed 표지가 있으면 after 목록을, 없으면 before 목록을 찍는다
PS = r'''#!/usr/bin/env bash
d=$FAKE_PS
if [ -e "$d/killed" ]; then cat "$d/after"; else cat "$d/before"; fi
'''
# readlink 대역(/proc/<pid>/cwd만 쓴다): FAKE_PS/cwd에 "pid 경로"가 있으면 그 경로, 없으면 키트 폴더
READLINK = r'''#!/usr/bin/env bash
p=${1#/proc/}; p=${p%%/*}
w=$(awk -v p="$p" '$1 == p { print $2 }' "$FAKE_PS/cwd" 2> /dev/null)
if [ -n "$w" ]; then echo "$w"; else (cd "$HOME/nav2fleet_real" && pwd -P); fi
'''


@pytest.fixture
def robot(tmp_path):
    home = tmp_path / "home"
    kit = home / "nav2fleet_real"
    (kit / "logs").mkdir(parents=True)
    for name, text in (("stop.sh", "echo not running\n"), ("bag_record.sh", "echo 'no recorder (no logs/bag.pid)'\n")):
        f = kit / name
        f.write_text("#!/usr/bin/env bash\n" + text, encoding="utf-8")
        f.chmod(0o755)
    stub = tmp_path / "stub"
    stub.mkdir()
    ps = stub / "ps"
    ps.write_text(PS, encoding="utf-8", newline="\n")
    ps.chmod(0o755)
    rl = stub / "readlink"
    rl.write_text(READLINK, encoding="utf-8", newline="\n")
    rl.chmod(0o755)
    fake = tmp_path / "ps"
    fake.mkdir()
    return {"home": home, "kit": kit, "stub": stub, "ps": fake, "kill_log": tmp_path / "kill.log"}


def unix(p: Path) -> str:
    if os.name != "nt":
        return str(p)
    return subprocess.run(["cygpath", "-u", str(p)], capture_output=True, text=True, check=True).stdout.strip()


def run(robot, mode, before, after=None, pid=None, cwd=None):
    (robot["ps"] / "cwd").write_text("".join(f"{p} {w}\n" for p, w in (cwd or {}).items()), encoding="utf-8")
    (robot["ps"] / "before").write_text("\n".join(before) + "\n", encoding="utf-8")
    (robot["ps"] / "after").write_text("\n".join(after if after is not None else before) + "\n", encoding="utf-8")
    if pid is not None:
        (robot["kit"] / "logs" / "launch.pid").write_text(f"{pid}\n", encoding="utf-8")
    env = dict(os.environ)
    env.update({
        "HOME": unix(robot["home"]),
        "PATH": unix(robot["stub"]) + os.pathsep + env["PATH"] if os.name != "nt" else unix(robot["stub"]) + ":/usr/bin:/bin",
        "FAKE_PS": unix(robot["ps"]),
        "KILL_LOG": unix(robot["kill_log"]),
        # kill 대역: 신호를 적고 killed 표지를 둔다. sleep 대역: 기다리지 않는다
        "BASH_FUNC_kill%%": '() {  echo "$*" >> "$KILL_LOG"; : > "$FAKE_PS/killed"; }',
        "BASH_FUNC_sleep%%": "() {  :; }",
    })
    with open(SCRIPT, "rb") as f:
        p = subprocess.run([BASH, "-s", mode], stdin=f, capture_output=True, env=env)
    out = (p.stdout + p.stderr).decode("utf-8", "replace")
    kills = robot["kill_log"].read_text(encoding="utf-8") if robot["kill_log"].exists() else ""
    return p.returncode, out, kills


def test_nothing_running(robot):
    code, out, _ = run(robot, "check", SSHD + DAEMON)
    assert code == 0, out
    assert "우리 스택: 그룹 없음" in out and "판정: 스택 없음" in out
    assert "그 밖의 ROS 프로세스: 0개" in out  # ros2 daemon은 세지 않는다


def test_finds_our_launch_without_a_pid_file(robot):
    code, out, _ = run(robot, "check", SSHD + OUR)
    assert code == 1, out
    assert "우리 스택: 그룹 4242, 프로세스 3개, 우두머리 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch ./real_pode.launch.py" in out
    assert "pid 파일: 없음" in out and "판정: 스택 돎" in out


def test_stale_pid_file_does_not_hide_the_launch(robot):
    code, out, _ = run(robot, "check", SSHD + OUR, pid=999)
    assert code == 1, out
    assert "pid 파일: 999 (그 그룹은 없다: 옛 pid 파일)" in out


def test_matching_pid_file(robot):
    code, out, _ = run(robot, "check", SSHD + OUR, pid=4242)
    assert code == 1 and "pid 파일: 4242 (위 그룹과 같다)" in out, out


def test_team_bringup_is_listed_not_ours(robot):
    code, out, _ = run(robot, "check", SSHD + DAEMON + TEAM)
    assert code == 3, out
    assert "우리 스택: 그룹 없음" in out and "그 밖의 ROS 프로세스: 2개" in out
    assert "pid 7000 그룹 7000 3600초 전 시작: /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch pinky_bringup" in out
    assert "_ros2_daemon" not in out


def test_orphans_of_a_dead_launch_in_the_pid_file_group(robot):
    orphans = [ln for ln in OUR[1:]]  # 우두머리(launch)만 죽고 자식이 같은 그룹 4242에 남음
    code, out, _ = run(robot, "check", SSHD + orphans, pid=4242)
    assert code == 3, out
    assert "!!! pid 파일: 4242 그룹이 살아 있는데 우리 launch가 아니다" in out
    assert "그 밖의 ROS 프로세스: 2개" in out


def test_zombies_do_not_count(robot):
    zombie = ["4242  4242 Z    600 [ros2] <defunct> real_pode.launch.py"]
    code, out, _ = run(robot, "check", SSHD + zombie)
    assert code == 0, out


def test_bag_recorder_counts_as_running(robot):
    code, out, _ = run(robot, "check", SSHD + BAG)
    assert code == 1 and "bag 녹화: pid 5100" in out, out


def test_stop_takes_down_the_group_the_pid_file_missed(robot):
    code, out, kills = run(robot, "stop", SSHD + OUR + BAG + TEAM, after=SSHD + TEAM)
    assert "-TERM -- -4242" in kills and "-INT 5100" in kills
    assert "7000" not in kills  # 팀원 bringup은 건드리지 않는다
    assert "-- stop.sh 끝 코드 0" in out and "pid 파일이 놓친 우리 그룹 4242에 TERM" in out
    assert code == 3 and "판정: 우리 스택 없음, 그 밖의 ROS 프로세스 있음" in out, out


def test_stop_clean_ends_with_nothing(robot):
    code, out, kills = run(robot, "stop", SSHD + OUR, after=SSHD)
    assert code == 0 and "판정: 스택 없음" in out, out
    assert kills.strip() == "-TERM -- -4242"


def test_stop_reports_a_group_that_survives(robot):
    code, out, _ = run(robot, "stop", SSHD + OUR, after=SSHD + OUR)
    assert code == 1 and "판정: 스택 돎" in out, out


def test_stop_with_nothing_sends_no_signal(robot):
    code, out, kills = run(robot, "stop", SSHD)
    assert code == 0 and kills == "", out


def test_bad_mode_and_missing_kit(robot):
    code, out, _ = run(robot, "start", SSHD)
    assert code == 2, out
    shutil.rmtree(robot["kit"])
    code, out, _ = run(robot, "check", SSHD)
    assert code == 2 and "~/nav2fleet_real 없음" in out, out


def test_a_launch_from_another_folder_is_not_ours(robot):
    # 같은 launch 파일이라도 키트 폴더 밖에서 띄운 것(팀원)은 끄지 않고 목록에만 둔다
    code, out, kills = run(robot, "stop", SSHD + OUR, cwd={"4242": "/home/pinky/team_ws"})
    assert kills == "", kills
    assert code == 3 and "우리 스택: 그룹 없음" in out and "pid 4242 그룹 4242" in out, out


def test_a_bag_recorder_from_another_folder_is_not_ours(robot):
    code, out, kills = run(robot, "stop", SSHD + BAG, cwd={"5100": "/home/pinky/vision"})
    assert kills == "", kills
    assert code == 3 and "bag 녹화: 없음" in out and "pid 5100" in out, out


def test_only_a_kit_script_left_in_the_pid_file_group(robot):
    watchdog = ["4270  4242 S    598 python3 /home/pinky/nav2fleet_real/cmd_watchdog.py /pode2/cmd_vel"]
    code, out, _ = run(robot, "check", SSHD + watchdog, pid=4242)
    assert code == 3, out
    assert "!!! pid 파일: 4242 그룹이 살아 있는데" in out and "cmd_watchdog.py" in out


def test_a_reused_pid_number_of_an_unrelated_daemon_is_just_an_old_pid_file(robot):
    # 재부팅 뒤 옛 pid 번호를 ROS와 무관한 데몬이 쓰면 옛 pid 파일일 뿐이다(시작을 막지 않는다)
    cron = ["2345  2345 Ss   100 /usr/sbin/cron -f -P"]
    code, out, _ = run(robot, "check", SSHD + cron, pid=2345, cwd={"2345": "/"})
    assert code == 0, out
    assert "pid 파일: 2345 (그 번호의 그룹은 ROS · 키트 프로세스가 아니다: 옛 pid 파일)" in out


def test_stop_does_not_run_stop_sh_on_a_foreign_launch_in_the_pid_file_group(robot):
    # 로봇의 stop.sh는 명령 줄만 본다: pid 파일 그룹이 다른 폴더의 같은 launch면 stop.sh를 부르지 않는다
    code, out, kills = run(robot, "stop", SSHD + OUR, pid=4242, cwd={"4242": "/home/pinky/team_ws"})
    assert "-- stop.sh 건너뜀" in out and "-- stop.sh 끝 코드" not in out, out
    assert kills == "" and code == 3, (kills, out)


def test_a_foreign_bag_recorder_with_an_unusual_path_is_not_missed(robot):
    bag = ["5100  5100 Sl   590 /usr/bin/python3 /usr/local/bin/ros2 bag record -a"]
    code, out, kills = run(robot, "check", SSHD + bag, cwd={"5100": "/home/pinky/vision"})
    assert code == 3 and "pid 5100" in out, out
