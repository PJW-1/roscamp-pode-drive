"""로봇 CPU 줄이기(robot_cpu_trim.sh)와 로봇 소스 확인(kit_check.sh): 가짜 ssh(셸 함수 대역)로 본다."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
KIT = ROOT / "tools" / "real_pode"
TRIM = KIT / "robot_cpu_trim.sh"
CHECK = KIT / "kit_check.sh"
BASH = shutil.which("bash") or "bash"

# ssh를 셸 함수로 바꾼다: 옵션을 떼고 원격 명령을 SSH_LOG에 적은 뒤, 가짜 로봇 HOME과 가짜 명령 PATH에서 돈다
RUN = r'''
ssh() {
  local opts=
  while [ $# -gt 0 ]; do case $1 in -o) opts="$opts $2"; shift 2;; -*) shift;; *) break;; esac; done
  local host=$1; shift
  local cmd="$*"
  printf '%s|%s|%s\n' "$host" "$opts" "${cmd//$'\n'/ }" >> "$SSH_LOG"  # 원격 명령 하나 = 한 줄
  [ -n "${SSH_FAIL_MATCH:-}" ] && [[ $cmd == *"$SSH_FAIL_MATCH"* ]] && return 255  # 접속 오류 대역
  HOME="$FAKE_HOME" PATH="$stub_dir:$PATH" bash -c "$*"
}
# Windows(Git Bash)에서 돌 때는 경로를 바꾼다
stub_dir=$(cygpath -u "$FAKE_STUB" 2> /dev/null || echo "$FAKE_STUB")
export stub_dir
export -f ssh
script=$1; shift
exec bash "$script" "$@"
'''


def _robot(tmp_path, running=False, sudo_ok=True, running_by_name=False):
    home = tmp_path / "home"
    (home / "nav2fleet_real" / "logs").mkdir(parents=True)
    stub = tmp_path / "stub"
    stub.mkdir()
    calls = tmp_path / "systemctl.log"
    stubs = {
        "systemctl": f'echo "$*" >> "{calls}"\ncase $1 in is-enabled) echo enabled;; is-active) echo active;;'
                     ' get-default) echo graphical.target;; esac\n',
        "pgrep": f'case "$*" in *-g*) exit {0 if running else 1};; *"-f "*) exit {0 if running_by_name else 1};; *) echo 1;; esac\n',
        "sudo": ('[ "$1" = -n ] && shift\n' + ('exec "$@"\n' if sudo_ok else 'echo "password required" >&2; exit 1\n')),
    }
    for name, body in stubs.items():
        (stub / name).write_text("#!/bin/bash\n" + body, encoding="utf-8")
        (stub / name).chmod(0o755)
    return home, stub, calls


def _run(tmp_path, script, *args, extra=None, home=None, stub=None):
    log = tmp_path / "ssh.log"
    env = dict(os.environ, SSH_LOG=str(log), FAKE_HOME=str(home or tmp_path),
               FAKE_STUB=str(stub or tmp_path), **(extra or {}))
    run = subprocess.run([BASH, "-c", RUN, "_", str(script), *args], env=env,
                         capture_output=True, text=True, encoding="utf-8", timeout=60)
    sent = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return run, sent


@pytest.mark.parametrize("script", [TRIM, CHECK])
def test_scripts_parse(script):
    assert subprocess.run([BASH, "-n", str(script)], capture_output=True).returncode == 0


def test_show_is_the_default_and_changes_nothing(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "보여 주기만 했다" in run.stdout
    for c in ("sudo -n systemctl disable --now jupyter.service", "sudo -n systemctl set-default multi-user.target",
              "sudo -n systemctl stop display-manager.service"):
        assert c in run.stdout
    assert "jupyter_enabled=enabled" in run.stdout and "default_target=graphical.target" in run.stdout
    assert sent and not any("sudo" in s for s in sent)
    assert all(c.split()[0] in ("is-enabled", "is-active", "get-default") for c in calls.read_text(encoding="utf-8").split("\n") if c)
    assert not any((home / "nav2fleet_real" / "logs").iterdir())


def test_apply_saves_the_state_then_turns_both_off(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    saved = (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").read_text(encoding="utf-8")
    assert "default_target=graphical.target" in saved and "jupyter_enabled=enabled" in saved
    done = calls.read_text(encoding="utf-8").splitlines()
    for c in ("disable --now jupyter.service", "set-default multi-user.target", "stop display-manager.service"):
        assert c in done


def test_apply_refuses_while_the_stack_runs(tmp_path):
    home, stub, calls = _robot(tmp_path, running=True)
    (home / "nav2fleet_real" / "logs" / "launch.pid").write_text("123\n", encoding="utf-8")
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "스택" in run.stdout
    assert not any("sudo -n systemctl" in s for s in sent)


def test_apply_refuses_when_only_the_launch_name_shows_it_running(tmp_path):
    home, stub, calls = _robot(tmp_path, running_by_name=True)  # logs/launch.pid 없음
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "스택" in run.stdout and "알 수 없다" not in run.stdout
    assert not any("sudo -n systemctl" in s for s in sent)


def test_apply_stops_when_the_stack_check_cannot_connect(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub,
                     extra={"SSH_FAIL_MATCH": "pgrep -g"})
    assert run.returncode == 1
    assert "멈춤" in run.stdout and "알 수 없다" in run.stdout
    assert not any("sudo -n systemctl" in s for s in sent)
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


def test_apply_stops_when_sudo_asks_for_a_password(tmp_path):
    home, stub, calls = _robot(tmp_path, sudo_ok=False)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "비밀번호" in run.stdout
    assert not any("sudo -n systemctl" in s for s in sent)
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


def test_revert_restores_the_saved_state(tmp_path):
    home, stub, calls = _robot(tmp_path)
    logs = home / "nav2fleet_real" / "logs"
    (logs / "cpu_trim_before.txt").write_text(
        "jupyter_enabled=enabled\njupyter_active=active\ndefault_target=graphical.target\n"
        "display_manager_active=active\n", encoding="utf-8")
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    done = calls.read_text(encoding="utf-8").splitlines()
    for c in ("set-default graphical.target", "enable jupyter.service", "start jupyter.service",
              "start display-manager.service"):
        assert c in done
    assert not (logs / "cpu_trim_before.txt").exists()
    assert len(list(logs.glob("cpu_trim_reverted_*.txt"))) == 1


@pytest.mark.parametrize("enabled, active, want, not_want", [
    ("enabled", "active", ["enable jupyter.service", "start jupyter.service"], ["disable jupyter.service", "stop jupyter.service"]),
    ("enabled", "inactive", ["enable jupyter.service", "stop jupyter.service"], ["disable jupyter.service", "start jupyter.service"]),
    ("disabled", "active", ["disable jupyter.service", "start jupyter.service"], ["enable jupyter.service", "stop jupyter.service"]),
    ("disabled", "inactive", ["disable jupyter.service", "stop jupyter.service"], ["enable jupyter.service", "start jupyter.service"]),
])
def test_revert_restores_jupyter_enabled_and_active_separately(tmp_path, enabled, active, want, not_want):
    home, stub, calls = _robot(tmp_path)
    logs = home / "nav2fleet_real" / "logs"
    (logs / "cpu_trim_before.txt").write_text(
        f"jupyter_enabled={enabled}\njupyter_active={active}\ndefault_target=graphical.target\n"
        "display_manager_active=inactive\n", encoding="utf-8")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    done = calls.read_text(encoding="utf-8").splitlines()
    for c in want:
        assert c in done
    for c in not_want:
        assert c not in done
    assert not any("--now" in c for c in done)


@pytest.mark.parametrize("args, extra", [(("pinky@robot", "now"), {}), ((), {}),
                                         (("pinky@robot",), {"SSH_MUX": "2"})])
def test_bad_arguments_exit_2_without_ssh(tmp_path, args, extra):
    run, sent = _run(tmp_path, TRIM, *args, extra=extra)
    assert run.returncode == 2
    assert sent == []


@pytest.mark.parametrize("mux, has", [("1", True), ("0", False)])
def test_ssh_mux_reuses_one_connection(tmp_path, mux, has):
    home, stub, _ = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", extra={"SSH_MUX": mux}, home=home, stub=stub)
    assert run.returncode == 0
    assert all(("ControlMaster=auto" in s) == has for s in sent)


@pytest.mark.skipif(shutil.which("git") is None, reason="git 없음")
def test_kit_check_matches_head_and_sees_a_changed_file(tmp_path):
    home = tmp_path / "home"
    src, kit = home / "nav2fleet_ws" / "src", home / "nav2fleet_real"
    src.mkdir(parents=True)
    pkgs = subprocess.run(
        [BASH, "-c", "git show HEAD:tools/real_pode/deploy.sh | sed -n '/^packages=(/,/)/p' | tr -d '()'"
                     " | sed 's/packages=//' | xargs"], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split()
    tar = subprocess.run(["git", "-C", str(ROOT), "archive", "HEAD", *pkgs, "tools/real_pode"],
                         capture_output=True, check=True).stdout
    subprocess.run(["tar", "-x", "-C", str(src)], input=tar, check=True)
    shutil.move(str(src / "tools" / "real_pode"), str(kit))
    (kit / "params").mkdir()
    (kit / "params" / "x.yaml").write_text("robot only\n", encoding="utf-8")  # HEAD에 없는 파일은 보지 않는다
    run, sent = _run(tmp_path, CHECK, "pinky@robot", str(ROOT), home=home)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "같음" in run.stdout
    first = next(p for p in (src / pkgs[1]).rglob("*") if p.is_file())
    first.write_bytes(first.read_bytes() + b"# changed\n")
    run, _ = _run(tmp_path, CHECK, "pinky@robot", str(ROOT), home=home)
    assert run.returncode == 1
    assert "다름" in run.stdout
