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

GOOD = dict(jen="enabled", jac="active", tgt="graphical.target", dm="active")
READ_ONLY = ("is-enabled", "is-active", "get-default")


def _robot(tmp_path, running=False, sudo_ok=True, running_by_name=False, g_rc=None, f_rc=None, state=None):
    """가짜 로봇. systemctl 대역은 상태를 파일(sysstate)에 들고 있어 바꾸는 명령이 상태를 실제로 바꾼다."""
    home = tmp_path / "home"
    (home / "nav2fleet_real" / "logs").mkdir(parents=True)
    stub = tmp_path / "stub"
    stub.mkdir()
    sysdir = tmp_path / "sysstate"
    sysdir.mkdir()
    for k, v in {**GOOD, **(state or {})}.items():
        (sysdir / k).write_bytes((v + "\n").encode("utf-8"))
    calls = tmp_path / "systemctl.log"
    g_rc = (0 if running else 1) if g_rc is None else g_rc
    f_rc = (0 if running_by_name else 1) if f_rc is None else f_rc
    systemctl = f'''S="{sysdir.as_posix()}"
echo "$*" >> "{calls.as_posix()}"
case $1 in
  is-enabled) cat $S/jen;;
  is-active) case $2 in jupyter.service) cat $S/jac;; *) cat $S/dm;; esac;;
  get-default) cat $S/tgt;;
  set-default) echo "$2" > $S/tgt;;
  enable|disable) echo "${{1}}d" > $S/jen
    if [ "$2" = --now ]; then [ "$1" = enable ] && echo active > $S/jac || echo inactive > $S/jac; fi;;
  start|stop) a=active; [ "$1" = stop ] && a=inactive
    case ${{@: -1}} in jupyter.service) echo $a > $S/jac;; *) echo $a > $S/dm;; esac;;
esac
'''
    stubs = {
        "systemctl": systemctl,
        "pgrep": f'echo "$*" >> "{(tmp_path / "pgrep.log").as_posix()}"\n'
                 f'case "$*" in *-g*) exit {g_rc};; *"-f "*) exit {f_rc};; *) echo 1;; esac\n',
        "flock": f'echo "$*" >> "{(tmp_path / "flock.log").as_posix()}"\nexit ${{FLOCK_RC:-0}}\n',
        "sudo": ('[ "$1" = -n ] && shift\n' + ('exec "$@"\n' if sudo_ok else 'echo "password required" >&2; exit 1\n')),
    }
    for name, body in stubs.items():
        (stub / name).write_bytes(("#!/bin/bash\n" + body).encode("utf-8"))
        (stub / name).chmod(0o755)
    return home, stub, calls


def _state(tmp_path):
    return {k: (tmp_path / "sysstate" / k).read_text(encoding="utf-8").strip() for k in GOOD}


def _mutations(calls):
    """바꾸는 systemctl 호출(읽기 명령 말고)."""
    if not calls.exists():
        return []
    return [c for c in calls.read_text(encoding="utf-8").splitlines() if c and c.split()[0] not in READ_ONLY]


def _run(tmp_path, script, *args, extra=None, home=None, stub=None):
    log = tmp_path / "ssh.log"
    env = dict(os.environ, SSH_LOG=str(log), FAKE_HOME=str(home or tmp_path),
               FAKE_STUB=str(stub or tmp_path), **(extra or {}))
    run = subprocess.run([BASH, "-c", RUN, "_", str(script), *args], env=env,
                         capture_output=True, text=True, encoding="utf-8", timeout=60)
    sent = log.read_text(encoding="utf-8").splitlines() if log.exists() else []
    return run, sent


def _saved(home, enabled="enabled", active="active", target="graphical.target", dm="active", drop=()):
    lines = {"jupyter_enabled": enabled, "jupyter_active": active, "default_target": target,
             "display_manager_active": dm}
    f = home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt"
    f.write_bytes("".join(f"{k}={v}\n" for k, v in lines.items() if k not in drop).encode("utf-8"))
    return f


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
    assert _mutations(calls) == []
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


def test_apply_checks_the_stack_and_changes_in_one_remote_shell_under_the_start_lock(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    checks = [s for s in sent if "pgrep -g" in s]
    assert len(checks) == 1 and "systemctl disable --now jupyter.service" in checks[0]  # 검사와 변경이 한 ssh
    assert "logs/start.lock" in checks[0]
    assert (tmp_path / "flock.log").read_text(encoding="utf-8").split() == ["-n", "9"]
    # 스택 확인이 launch 이름 패턴으로 간다
    assert "-f [r]os2 launch|[r]eal_pode.launch.py" in (tmp_path / "pgrep.log").read_text(encoding="utf-8")


def test_apply_and_revert_stop_when_start_sh_holds_the_lock(tmp_path):
    for mode in ("apply", "revert"):
        home, stub, calls = _robot(tmp_path / mode)
        _saved(home)
        run, _ = _run(tmp_path / mode, TRIM, "pinky@robot", mode, home=home, stub=stub, extra={"FLOCK_RC": "1"})
        assert run.returncode == 1 and "start.sh" in run.stdout, run.stdout
        assert _mutations(calls) == []


def test_apply_refuses_while_the_stack_runs(tmp_path):
    home, stub, calls = _robot(tmp_path, running=True)
    (home / "nav2fleet_real" / "logs" / "launch.pid").write_text("123\n", encoding="utf-8")
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "스택" in run.stdout
    assert _mutations(calls) == []


def test_apply_refuses_when_only_the_launch_name_shows_it_running(tmp_path):
    home, stub, calls = _robot(tmp_path, running_by_name=True)  # logs/launch.pid 없음
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "스택" in run.stdout and "알 수 없다" not in run.stdout
    assert _mutations(calls) == []


def test_apply_stops_when_the_stack_check_cannot_connect(tmp_path):
    home, stub, calls = _robot(tmp_path)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub,
                     extra={"SSH_FAIL_MATCH": "pgrep -g"})
    assert run.returncode == 1
    assert "멈춤" in run.stdout and "알 수 없다" in run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


@pytest.mark.parametrize("pid, g_rc, f_rc", [(True, 2, 1), (True, 127, 1), (False, 1, 2), (True, 1, 3), (True, 2, 0)])
def test_apply_stops_when_either_pgrep_errors(tmp_path, pid, g_rc, f_rc):
    home, stub, calls = _robot(tmp_path, g_rc=g_rc, f_rc=f_rc)
    if pid:
        (home / "nav2fleet_real" / "logs" / "launch.pid").write_text("123\n", encoding="utf-8")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "멈춤" in run.stdout and "알 수 없다" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


def test_apply_stops_when_sudo_asks_for_a_password(tmp_path):
    home, stub, calls = _robot(tmp_path, sudo_ok=False)
    run, sent = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "비밀번호" in run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


@pytest.mark.parametrize("key, bad", [("jen", "Failed to connect to bus"), ("jen", "static"), ("jac", "activating"),
                                      ("tgt", "rescue.target"), ("dm", "Failed to get properties"), ("dm", "")])
def test_apply_changes_nothing_when_the_state_cannot_be_read(tmp_path, key, bad):
    home, stub, calls = _robot(tmp_path, state={key: bad})
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 1
    assert "멈춤" in run.stdout and "상태" in run.stdout, run.stdout
    assert _mutations(calls) == []
    assert not (home / "nav2fleet_real" / "logs" / "cpu_trim_before.txt").exists()


def test_revert_restores_the_saved_state(tmp_path):
    home, stub, calls = _robot(tmp_path)
    logs = home / "nav2fleet_real" / "logs"
    _saved(home)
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
    _saved(home, enabled=enabled, active=active, dm="inactive")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    done = calls.read_text(encoding="utf-8").splitlines()
    for c in want:
        assert c in done
    for c in not_want:
        assert c not in done
    assert not any("--now" in c for c in done)


def test_revert_stops_the_display_manager_when_it_was_off_before(tmp_path):
    home, stub, calls = _robot(tmp_path)  # 지금은 돈다(apply 뒤 다시 켜졌다고 본다)
    _saved(home, dm="inactive")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert "stop display-manager.service" in calls.read_text(encoding="utf-8").splitlines()
    assert _state(tmp_path)["dm"] == "inactive"


@pytest.mark.parametrize("kw", [dict(drop=("jupyter_active",)), dict(drop=("display_manager_active",)),
                                dict(drop=("default_target",)), dict(drop=("jupyter_enabled",)),
                                dict(active="activating"), dict(dm="failed"), dict(enabled="static"),
                                dict(target="rescue.target")])
def test_revert_changes_nothing_when_the_saved_file_is_incomplete_or_odd(tmp_path, kw):
    home, stub, calls = _robot(tmp_path)
    f = _saved(home, **kw)
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 1, run.stdout
    assert "멈춤" in run.stdout
    assert _mutations(calls) == []
    assert f.exists() and not list(f.parent.glob("cpu_trim_reverted_*.txt"))  # 상태 파일을 옮기지 않았다


def test_revert_without_a_saved_file_refuses_unless_1204_is_assumed(tmp_path):
    home, stub, calls = _robot(tmp_path, state=dict(tgt="multi-user.target", jen="disabled", jac="inactive", dm="inactive"))
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 1
    assert "상태 파일이 없다: 되돌릴 기준이 없다" in run.stdout
    assert _mutations(calls) == []
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub, extra={"REVERT_ASSUME_1204": "1"})
    assert run.returncode == 0, run.stdout + run.stderr
    assert _state(tmp_path) == GOOD  # 12-04에 본 상태


@pytest.mark.parametrize("dm", ["active", "inactive"])
@pytest.mark.parametrize("jen, jac", [("enabled", "active"), ("enabled", "inactive"),
                                      ("disabled", "active"), ("disabled", "inactive")])
def test_apply_then_revert_gives_back_the_first_state(tmp_path, jen, jac, dm):
    first = dict(jen=jen, jac=jac, tgt="graphical.target", dm=dm)
    home, stub, calls = _robot(tmp_path, state=first)
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "apply", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert _state(tmp_path) == dict(jen="disabled", jac="inactive", tgt="multi-user.target", dm="inactive")
    run, _ = _run(tmp_path, TRIM, "pinky@robot", "revert", home=home, stub=stub)
    assert run.returncode == 0, run.stdout + run.stderr
    assert _state(tmp_path) == first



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
    assert "소스 파일 내용만 견줬다" in run.stdout and "colcon build 끝 코드" in run.stdout
    first = next(p for p in (src / pkgs[1]).rglob("*") if p.is_file())
    first.write_bytes(first.read_bytes() + b"# changed\n")
    run, _ = _run(tmp_path, CHECK, "pinky@robot", str(ROOT), home=home)
    assert run.returncode == 1
    assert "다름" in run.stdout and "소스 파일 내용만 견줬다" not in run.stdout
