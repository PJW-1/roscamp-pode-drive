"""run_lib.sh(판 스크립트 도우미): 감시가 죽으면 판을 멈추고, 기준은 커밋한 파일 값만 쓰는지 시험한다."""
import json
import os
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
LIB = HERE / "run_lib.sh"
CRIT = HERE / "criteria_gap4.json"
CORNER = HERE / "criteria_gap4_corner.json"
CLEAN_ENV = {k: v for k, v in os.environ.items()
             if k not in ("ROS2", "NVIDIA_SMI", "MEMINFO", "PARAM_AFTER_S", "GPU_AFTER_S", "STOP_WAIT_S",
                          "WATCH_INTERVAL", "MEM_MIN_MB")}


def sh(script: str, env=None, timeout=60) -> subprocess.CompletedProcess:
    return subprocess.run(["bash", "-c", f'source "{LIB}"\n{script}'], env=env or CLEAN_ENV,
                          capture_output=True, text=True, timeout=timeout)


def fake_watcher(tmp: Path, body: str) -> Path:
    p = tmp / "watch.sh"
    p.write_text(f"#!/usr/bin/env bash\n{body}\n")
    return p


GUARD = '''
out={out}; mkdir -p "$out"
setsid sleep 40 &
lp=$!
guard_run "{watch}" "$lp" "$out" "$(date +%s)" t1 10 1500
rc=$?
sleep 0.5
if proc_alive "$lp"; then echo RUN_ALIVE; else echo RUN_STOPPED; fi
echo "rc=$rc"
'''


def test_a_watcher_that_fails_stops_the_run(tmp_path):
    w = fake_watcher(tmp_path, "exit 1")
    r = sh(GUARD.format(out=tmp_path / "o", watch=w))
    assert "RUN_STOPPED" in r.stdout and "rc=1" in r.stdout, r.stdout + r.stderr
    assert (tmp_path / "o" / "WATCHSTOP").exists()
    assert "WATCHSTOP" in (tmp_path / "o" / "run_meta.txt").read_text()


def test_a_watcher_killed_by_a_signal_stops_the_run(tmp_path):
    w = fake_watcher(tmp_path, "kill -TERM $$; sleep 5")
    r = sh(GUARD.format(out=tmp_path / "o", watch=w))
    assert "RUN_STOPPED" in r.stdout and "rc=1" in r.stdout, r.stdout + r.stderr
    assert (tmp_path / "o" / "WATCHSTOP").exists()


def test_a_watcher_that_returns_while_the_run_is_alive_stops_it(tmp_path):
    w = fake_watcher(tmp_path, "exit 0")
    r = sh(GUARD.format(out=tmp_path / "o", watch=w))
    assert "RUN_STOPPED" in r.stdout and "rc=1" in r.stdout
    assert (tmp_path / "o" / "WATCHSTOP").exists()


def test_a_normal_watcher_end_after_the_run_is_fine(tmp_path):
    w = fake_watcher(tmp_path, 'while kill -0 "$1" 2>/dev/null && [ "$(ps -o stat= -p "$1")" != Z ]; do sleep 0.2; done; exit 0')
    out = tmp_path / "o"
    r = sh(f'''
out={out}; mkdir -p "$out"
setsid sleep 1 &
lp=$!
guard_run "{w}" "$lp" "$out" "$(date +%s)" t1 10 1500
echo "rc=$?"
''')
    assert "rc=0" in r.stdout, r.stdout + r.stderr
    assert not (out / "WATCHSTOP").exists()


def test_the_watcher_gets_the_criteria_values(tmp_path):
    w = fake_watcher(tmp_path, f'echo "$5 $6" > {tmp_path}/args')
    out = tmp_path / "o"
    sh(f'''
out={out}; mkdir -p "$out"
setsid sleep 0.2 &
lp=$!; sleep 0.5
guard_run "{w}" "$lp" "$out" "$(date +%s)" t1 10 1500
''')
    assert (tmp_path / "args").read_text().split() == ["10", "1500"]


def test_criteria_are_read_from_the_committed_file():
    r = sh(f'read_criteria "{CRIT}" && echo "$C_MEM_MIN_MB $C_WATCH_INTERVAL_S $C_RUN_TIMEOUT_MIN $C_RTF_RETRIES $C_GAP_O $C_GAP_N"')
    assert r.returncode == 0 and r.stdout.split() == ["1500", "10", "15", "2", "0.03", "0.04"], r.stdout + r.stderr
    # 12-10 파일: 판정 칸 N, 모서리 둘 다 0(키 없음), 순서는 5.2절
    r = sh(f'read_criteria "{CRIT}" && echo "$C_CELL_N $C_CORNER_O $C_CORNER_N $C_ORDER"')
    assert r.stdout.split() == ["N", "0.0", "0.0", *"O N N O O N N O O N".split()], r.stdout + r.stderr


def test_the_corner_criteria_give_cell_n2_with_its_radius_and_order():
    r = sh(f'read_criteria "{CORNER}" && echo "$C_GAP_O $C_GAP_N $C_CELL_N $C_CORNER_O $C_CORNER_N $C_ORDER"')
    assert r.returncode == 0, r.stdout + r.stderr
    assert r.stdout.split() == ["0.03", "0.04", "N2", "0.0", "0.12", *"O N2 N2 O O N2 N2 O O N2".split()]


@pytest.mark.parametrize("edit", [
    lambda c: c["cells"]["N2"].update(corner_m=0.10),
    lambda c: c["cells"]["O"].update(corner_m=0.12),
    lambda c: c["cells"]["N2"].update(gap_m=0.05),
    lambda c: c.update(order=["O", "N2"]),
    lambda c: c.update(order=["O", "N", "N", "O", "O", "N", "N", "O", "O", "N"]),
])
def test_corner_criteria_other_than_the_plan_are_refused(tmp_path, edit):
    c = json.loads(CORNER.read_text(encoding="utf-8"))
    edit(c)
    p = tmp_path / "c.json"
    p.write_text(json.dumps(c))
    assert sh(f'read_criteria "{p}"').returncode != 0


def test_bad_criteria_values_are_refused(tmp_path):
    bad = json.loads(CRIT.read_text())
    bad["mem_min_mb"] = "lots"
    p = tmp_path / "c.json"
    p.write_text(json.dumps(bad))
    assert sh(f'read_criteria "{p}"').returncode != 0


def test_environment_overrides_are_refused():
    for var in ("WATCH_INTERVAL", "MEM_MIN_MB", "MEMINFO", "ROS2", "NVIDIA_SMI", "PARAM_AFTER_S", "GPU_AFTER_S",
                "STOP_WAIT_S", "BASH_ENV", "ENV", "RGIT_MNT"):
        r = sh("refuse_overrides", env=dict(CLEAN_ENV, **{var: "1"}))
        assert r.returncode != 0 and var in r.stdout, var
    assert sh("refuse_overrides").returncode == 0


def test_an_uncommitted_criteria_file_is_refused(tmp_path):
    repo = tmp_path / "repo"
    repo.mkdir()
    g = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run(["git", "init", "-q", str(repo)], check=True)
    (repo / "c.json").write_text("{}\n")
    subprocess.run([*g, "add", "c.json"], check=True)
    subprocess.run([*g, "commit", "-qm", "c"], check=True)
    assert sh(f'criteria_committed "{repo}" "{repo}/c.json"').returncode == 0
    (repo / "c.json").write_text('{"mem_min_mb": 1}\n')
    assert sh(f'criteria_committed "{repo}" "{repo}/c.json"').returncode != 0
    (repo / "d.json").write_text("{}\n")
    assert sh(f'criteria_committed "{repo}" "{repo}/d.json"').returncode != 0


def test_stop_group_reports_a_group_that_survives():
    # kill을 막아 신호가 듣지 않는 무리를 흉내 낸다
    r = sh('''
setsid sleep 30 &
lp=$!
kill() { :; }
stop_group "$lp" 1
echo "rc=$?"
builtin kill -KILL -- "-$lp"
''', timeout=40)
    assert "rc=1" in r.stdout, r.stdout + r.stderr


def test_stop_group_confirms_a_stopped_group():
    r = sh('''
setsid sleep 30 &
lp=$!
stop_group "$lp" 1
echo "rc=$?"
''')
    assert "rc=0" in r.stdout, r.stdout + r.stderr


def test_stop_group_never_signals_pgid_0_or_1_or_garbage():
    r = sh('kill() { echo "SIGNALLED $*"; }; for g in 0 1 -3 x 1x; do stop_group "$g" 1; echo "rc=$?"; done')
    assert "SIGNALLED" not in r.stdout and r.stdout.count("rc=2") == 5, r.stdout


def _repo(tmp_path, text):
    repo = tmp_path / "repo"
    repo.mkdir()
    g = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run(["git", "init", "-q", str(repo)], check=True)
    (repo / "c.json").write_text(text)
    subprocess.run([*g, "add", "c.json"], check=True)
    subprocess.run([*g, "commit", "-qm", "c"], check=True)
    return repo


def test_the_snapshot_is_the_committed_blob(tmp_path):
    import hashlib
    repo = _repo(tmp_path, '{"a": 1}\n')
    snap = tmp_path / "snap.json"
    r = sh(f'snapshot_criteria "{repo}" "{repo}/c.json" "{snap}" && echo "sha=$CRIT_SHA"')
    assert r.returncode == 0, r.stdout + r.stderr
    assert snap.read_text() == '{"a": 1}\n'
    assert f"sha={hashlib.sha256(snap.read_bytes()).hexdigest()}" in r.stdout
    (repo / "c.json").write_text('{"a": 2}\n')
    assert sh(f'snapshot_criteria "{repo}" "{repo}/c.json" "{tmp_path}/s2.json"').returncode != 0


def test_criteria_unchanged_catches_an_edit_during_the_runs(tmp_path):
    import hashlib
    repo = _repo(tmp_path, '{"a": 1}\n')
    sha = hashlib.sha256(b'{"a": 1}\n').hexdigest()
    assert sh(f'criteria_unchanged "{repo}" "{repo}/c.json" {sha}').returncode == 0
    (repo / "c.json").write_text('{"a": 2}\n')
    assert sh(f'criteria_unchanged "{repo}" "{repo}/c.json" {sha}').returncode != 0


def test_a_stop_marker_blocks_new_runs(tmp_path):
    assert sh(f'refuse_if_stopped "{tmp_path}"').returncode == 0
    r = sh(f'mark_stop "{tmp_path}" "watcher died in 3_N"; refuse_if_stopped "{tmp_path}"')
    assert r.returncode != 0 and "watcher died in 3_N" in r.stdout
