"""env_gap4.sh: 학원 PC · 집 PC의 ROS 환경 읽기, 윈도에서 만든 작업 트리의 git, 판 도구의 도메인 기본값."""
import os
import re
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
ENV = HERE / "env_gap4.sh"
JAZZY = Path("/opt/ros/jazzy/setup.bash").exists()


def sh(script: str, env=None) -> subprocess.CompletedProcess:
    return subprocess.run(["bash", "-c", f'source "{ENV}"\n{script}'], env=env or dict(os.environ),
                          capture_output=True, text=True, timeout=120)


# ---- source_deps: 학원 PC 경로가 있으면 그것(예전 그대로), 없으면 집 PC 경로 ----
def _home(tmp_path: Path, academy: bool, home: bool, ros2_ws: bool = True) -> Path:
    h = tmp_path / "home"
    files = []
    if academy:
        files.append("pinky_pro/install/local_setup.bash")
        if ros2_ws:
            files.append("ros2_ws/install/local_setup.bash")
    if home:
        files += ["ros2_deps_ws/install/setup.bash", "pinky_deps_ws/install/local_setup.bash"]
        (h / "ort_probe/x/opt/ros/jazzy").mkdir(parents=True)
    for f in files:
        p = h / f
        p.parent.mkdir(parents=True, exist_ok=True)
        # 읽힌 파일을 SOURCED에 남긴다
        p.write_text(f'SOURCED="$SOURCED {f.split("/")[0]}"\n', encoding="utf-8")
    h.mkdir(exist_ok=True)
    return h


def _deps(home: Path) -> subprocess.CompletedProcess:
    return sh('SOURCED=""; set +u; source_deps; rc=$?; echo "rc=$rc sourced=$SOURCED"; echo "ament=$AMENT_PREFIX_PATH"',
              env=dict(os.environ, HOME=str(home)))


@pytest.mark.skipif(not JAZZY, reason="ROS 2 Jazzy 없음")
def test_the_academy_overlays_are_used_when_present(tmp_path):
    home = _home(tmp_path, academy=True, home=True)
    r = _deps(home)
    assert "rc=0 sourced= pinky_pro ros2_ws" in r.stdout, r.stdout + r.stderr
    assert f"{home}/ort_probe" not in r.stdout


@pytest.mark.skipif(not JAZZY, reason="ROS 2 Jazzy 없음")
def test_the_home_overlays_are_used_without_the_academy_ones(tmp_path):
    home = _home(tmp_path, academy=False, home=True)
    r = _deps(home)
    assert "rc=0 sourced= ros2_deps_ws pinky_deps_ws" in r.stdout, r.stdout + r.stderr
    assert f"ament={home}/ort_probe/x/opt/ros/jazzy:" in r.stdout


@pytest.mark.skipif(not JAZZY, reason="ROS 2 Jazzy 없음")
@pytest.mark.parametrize("academy, home, ros2_ws", [(True, False, False), (False, False, True)])
def test_missing_overlays_fail(tmp_path, academy, home, ros2_ws):
    r = _deps(_home(tmp_path, academy=academy, home=home, ros2_ws=ros2_ws))
    assert "rc=0" not in r.stdout, r.stdout


def test_no_script_sources_the_academy_paths_directly():
    for name in ("build_gap4.sh", "headless_gap4.sh", "run_gap4.sh", "chain_gap4.sh"):
        text = (HERE / name).read_text(encoding="utf-8")
        assert "pinky_pro/install" not in text and "ros2_ws/install" not in text, name
        assert "source_deps" in text, name


# ---- rgit: 윈도에서 만든 작업 트리(.git 파일의 gitdir가 X:/...)도 읽는다 ----
def test_wsl_gitdir_maps_a_windows_gitdir(tmp_path):
    wt, mnt = tmp_path / "wt", tmp_path / "mnt"
    wt.mkdir()
    (mnt / "c").mkdir(parents=True)
    (wt / ".git").write_text("gitdir: C:/Users/u/repo/.git/worktrees/wt\r\n", encoding="utf-8")
    r = sh(f'wsl_gitdir "{wt}" "{mnt}"')
    assert r.returncode == 0 and r.stdout.strip() == f"{mnt}/c/Users/u/repo/.git/worktrees/wt"
    (wt / ".git").write_text("gitdir: /home/u/repo/.git/worktrees/wt\n", encoding="utf-8")
    assert sh(f'wsl_gitdir "{wt}" "{mnt}"').returncode != 0
    (wt / ".git").write_text("gitdir: D:/x\n", encoding="utf-8")
    assert sh(f'wsl_gitdir "{wt}" "{mnt}"').returncode != 0  # /mnt/d 없음
    (wt / ".git").unlink()
    (wt / ".git").mkdir()
    assert sh(f'wsl_gitdir "{wt}" "{mnt}"').returncode != 0


def _git(*args, cwd=None):
    g = ["git", "-c", "user.name=t", "-c", "user.email=t@t"]
    return subprocess.run([*g, *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


def test_rgit_reads_a_worktree_whose_gitdir_is_a_windows_path(tmp_path):
    repo = tmp_path / "repo"
    _git("init", "-q", str(repo))
    (repo / "a.txt").write_text("a\n")
    _git("-C", str(repo), "add", "a.txt")
    _git("-C", str(repo), "commit", "-qm", "a")
    wt = tmp_path / "wt"
    _git("-C", str(repo), "worktree", "add", "-q", str(wt))
    head = _git("-C", str(wt), "rev-parse", "HEAD")
    # 윈도 git이 쓴 꼴로 바꾼다: gitdir: Z:/<절대 경로>, 드라이브 z는 / 를 가리키게
    real = (wt / ".git").read_text().split("gitdir: ", 1)[1].strip()
    (wt / ".git").write_text(f"gitdir: Z:{real}\n")
    mnt = tmp_path / "mnt"
    mnt.mkdir()
    (mnt / "z").symlink_to("/")
    env = dict(os.environ, RGIT_MNT=str(mnt))
    r = sh(f'rgit "{wt}" rev-parse HEAD', env=env)
    assert r.returncode == 0 and r.stdout.strip() == head, r.stdout + r.stderr
    r = sh(f'rgit "{wt}" status --porcelain', env=env)
    assert r.returncode == 0 and r.stdout == ""
    # 보통 작업 트리는 git -C 그대로
    assert sh(f'rgit "{repo}" rev-parse HEAD').stdout.strip() == head


# ---- 도메인 기본값: 헤드리스 · 단위 시험 38, Gazebo 44(pc/central 시험의 57 ~ 66, 다른 창의 31 ~ 36 · 39 · 41 · 43 밖) ----
def test_domain_defaults_stay_off_the_busy_ones():
    head = (HERE / "headless_gap4.sh").read_text(encoding="utf-8")
    run = (HERE / "run_gap4.sh").read_text(encoding="utf-8")
    chain = (HERE / "chain_gap4.sh").read_text(encoding="utf-8")
    assert "DOMAIN=${DOMAIN:-38}" in head
    assert "DOMAIN=${DOMAIN:-44}" in run
    assert "ROS_DOMAIN_ID=38" in chain
    busy = {*range(31, 37), 39, 41, 43, *range(50, 67), 85, 86, 94, 95, *range(100, 126)}
    for text in (head, run, chain):
        for m in re.findall(r"DOMAIN(?:_ID)?=\$\{DOMAIN:-(\d+)\}|ROS_DOMAIN_ID=(\d+)", text):
            for v in m:
                assert not v or int(v) not in busy, v


# ---- 집 PC 두 칸 · GPU(사용자 12-11 19시) ----
def test_chain_and_run_share_the_lock_files_and_default_to_slot_1():
    chain = (HERE / "chain_gap4.sh").read_text(encoding="utf-8")
    run = (HERE / "run_gap4.sh").read_text(encoding="utf-8")
    assert "export HEAVY=${HEAVY:-$HOME/ros2camp/.heavy_run.lock} GZLOCK=${GZLOCK:-$HOME/ros2camp/academy_1207_pm/gz.lock}" in chain
    assert 'exec 8> "$HEAVY"' in chain and 'exec 7> "$GZLOCK"' in chain
    assert "HEAVY=${HEAVY:-$HOME/ros2camp/.heavy_run.lock}" in run and "GZLOCK=${GZLOCK:-$HOME/ros2camp/academy_1207_pm/gz.lock}" in run


def test_other_gz_check_stays_on_unless_asked_and_wsl_uses_d3d12():
    run = (HERE / "run_gap4.sh").read_text(encoding="utf-8")
    assert '[ "${ALLOW_OTHER_GZ:-0}" = 1 ] || return 0' in run  # 기본은 어떤 gz sim이든 센다
    assert "GZ_PGREP_PAT" not in run  # 시험용 패턴을 실제 판이 받지 않는다
    assert "[ -e /dev/dxg ] && export GALLIUM_DRIVER=d3d12" in run
    # 렌더러를 바꾼 뒤에 소프트웨어 렌더링 변수를 지우지 않는다(순서 무관하지만 LIBGL_ALWAYS_SOFTWARE는 지운다)
    assert "LIBGL_ALWAYS_SOFTWARE" in run


def _gz_running_src():
    run = (HERE / "run_gap4.sh").read_text(encoding="utf-8")
    start = run.index("gz_running() {")
    return run[start:run.index("\n}\n", start) + 3]


@pytest.mark.skipif(sys.platform == "win32", reason="/proc는 리눅스(WSL)에서")
@pytest.mark.parametrize("allow, part, want", [
    ("0", "someone_else", 0),   # 기본: 어떤 gz sim이든 있으면 막는다
    ("1", "someone_else", 1),   # 두 칸: 다른 창의 gz sim은 세지 않는다
    ("1", "fleet_gz_44", 0),    # 두 칸이어도 우리 파티션에 남은 gz sim은 막는다
])
def test_gz_running_counts_only_our_partition_in_two_slot_mode(allow, part, want):
    """판마다 하는 검사도 ALLOW_OTHER_GZ=1이면 우리 GZ_PARTITION(fleet_gz_$DOMAIN)의 gz sim만 센다."""
    import subprocess as sp
    import time
    pat = f"^fakegz_{os.getpid()}_sim"
    fake = sp.Popen(["bash", "-c", f'exec -a "fakegz_{os.getpid()}_sim" sleep 30'],
                    env={**os.environ, "GZ_PARTITION": part})
    try:
        time.sleep(0.3)
        # 진짜 gz sim 대신 가짜 이름만 찾도록 pgrep을 셸 함수로 덮는다(다른 창의 판을 건드리지 않게)
        shim = f'pgrep() {{ command pgrep -f "{pat}"; }}\n'
        r = sp.run(["bash", "-c", shim + _gz_running_src() + "gz_running; echo rc=$?"],
                   env={**os.environ, "ALLOW_OTHER_GZ": allow, "DOMAIN": "44"},
                   capture_output=True, text=True, timeout=20)
        assert f"rc={want}" in r.stdout, (r.stdout, r.stderr)
    finally:
        fake.kill()
        fake.wait()


def test_both_gz_checks_use_gz_running():
    run = (HERE / "run_gap4.sh").read_text(encoding="utf-8")
    assert 'if gz_running; then echo "gz sim already running; abort"; exit 1; fi' in run
    assert 'if gz_running; then stop_all "gz sim running before $name"; fi' in run
    assert run.count('pgrep -f "^(ruby [^ ]*)?gz sim"') == 1  # gz_running() 안에만


@pytest.mark.skipif(sys.platform == "win32", reason="/proc는 리눅스(WSL)에서")
def test_gz_running_blocks_a_live_gz_whose_environment_cannot_be_read(tmp_path):
    """두 칸 모드에서 환경을 읽지 못한 살아 있는 gz sim은 막는다(읽기 실패가 통과가 되지 않게)."""
    import subprocess as sp
    fakeproc = tmp_path / "proc"
    (fakeproc / "4242").mkdir(parents=True)  # 살아 있으나 environ이 없다
    src = _gz_running_src().replace("/proc/", f"{fakeproc}/")
    shim = "pgrep() { echo 4242; }\n"
    r = sp.run(["bash", "-c", shim + src + "gz_running; echo rc=$?"],
               env={**os.environ, "ALLOW_OTHER_GZ": "1", "DOMAIN": "44"}, capture_output=True, text=True, timeout=20)
    assert "rc=0" in r.stdout, (r.stdout, r.stderr)
    (fakeproc / "4242").rmdir()  # 사이에 끝났으면 세지 않는다
    r = sp.run(["bash", "-c", shim + src + "gz_running; echo rc=$?"],
               env={**os.environ, "ALLOW_OTHER_GZ": "1", "DOMAIN": "44"}, capture_output=True, text=True, timeout=20)
    assert "rc=1" in r.stdout, (r.stdout, r.stderr)


# ---- 앞단만(PRE_ONLY=1): 남의 Gazebo 판이 칸 1을 쓰는 동안 칸 2로 빌드 · 단위 시험 · 헤드리스를 먼저 돈다(12-11 21시) ----
def test_pre_only_skips_the_gz_lock_and_stops_before_gazebo():
    chain = (HERE / "chain_gap4.sh").read_text(encoding="utf-8")
    pre_lock = chain.index('if [ "${PRE_ONLY:-0}" != 1 ]; then')
    gz_lock = chain.index('exec 7> "$GZLOCK"')
    assert pre_lock < gz_lock < chain.index("fi", gz_lock)  # gz.lock은 앞단만일 때 잡지 않는다
    assert chain.index('exec 8> "$HEAVY"') < pre_lock  # 무거운 작업 잠금(칸)은 늘 잡는다
    stop = chain.index('step "pre-only: stop before gazebo"; exit 0')
    assert chain.index('step "headless"') < stop < chain.index('step "gazebo"') < chain.index("run_gap4.sh", stop)
    assert chain.count("run_gap4.sh") == 1 + chain[:stop].count("run_gap4.sh")  # Gazebo 판은 멈춤 뒤에만 부른다


# ---- 앞단만 뒤 Gazebo만(GZ_ONLY=1): 같은 커밋 · 계획의 앞단 통과 기록, 빌드 폴더 잠금, 지금 트리 검사(Codex 12-11 21:43) ----
def test_gz_only_needs_a_passed_pre_run_of_this_commit_and_plan():
    chain = (HERE / "chain_gap4.sh").read_text(encoding="utf-8")
    gz = chain.index('if [ "${GZ_ONLY:-0}" = 1 ]; then')
    check = chain.index('[ "$(cat "$PRE_OK" 2>/dev/null)" = "$FULL_REV $TAG" ] || {', gz)
    run = chain.index('LOCKS_INHERITED=1 bash "$HERE/run_gap4.sh"', gz)
    assert check < run < chain.index('step "build"')  # 기록을 본 뒤에만 판, 빌드 · 시험은 다시 하지 않는다
    assert chain.index('[ -z "$st" ] || { echo "worktree dirty; stop"; exit 1; }') < gz  # 판 직전 지금 트리를 본다
    assert chain.index('FULL_REV=$(rgit "$W" rev-parse HEAD)') < gz


def test_pre_ok_is_cleared_first_and_written_only_after_headless_passes():
    chain = (HERE / "chain_gap4.sh").read_text(encoding="utf-8")
    clear = chain.index('rm -f "$PRE_OK"')
    write = chain.index('echo "$FULL_REV $TAG" > "$PRE_OK"')
    assert chain.index('if [ "${GZ_ONLY:-0}" = 1 ]; then') < clear < chain.index('step "build"')
    assert chain.index('|| { echo "headless failed; stop (see $HR)"; exit 1; }') < write
    assert write < chain.index('step "pre-only: stop before gazebo"')
    assert chain.count('> "$PRE_OK"') == 1


def test_every_mode_holds_the_build_dir_lock_and_modes_do_not_mix():
    chain = (HERE / "chain_gap4.sh").read_text(encoding="utf-8")
    lock = chain.index('exec 6> "$B/.chain.lock"')
    assert chain.index('flock 8 ||') < lock < chain.index('flock 6 ||') < chain.index('if [ "${GZ_ONLY:-0}" = 1 ]; then')
    assert 'PRE_ONLY=1 and GZ_ONLY=1 together' in chain
    assert chain.index('PRE_ONLY=1 and GZ_ONLY=1 together') < chain.index('exec 8> "$HEAVY"')


# ---- 사슬 모드를 실제로 돌려 본다(가짜 빌드 · 시험 · 헤드리스 · 판, Codex 12-11 21:47) ----
_STUB_ENV = 'rgit() { local w=$1; shift; git -C "$w" "$@"; }\nsource_deps() { return 0; }\n'
_STUB_STEP = '#!/usr/bin/env bash\necho {name} >> "$FAKE_LOG"\n{extra}exit ${{{rc}:-0}}\n'


def _chain_tree(tmp_path: Path, headless_extra: str = "") -> dict:
    w = tmp_path / "w"
    s = w / "results" / "d" / "f" / "scripts"
    s.mkdir(parents=True)
    (s / "chain_gap4.sh").write_bytes((HERE / "chain_gap4.sh").read_bytes())
    (s / "env_gap4.sh").write_text(_STUB_ENV, encoding="utf-8")
    (s / "build_gap4.sh").write_text(_STUB_STEP.format(
        name="build", extra='mkdir -p "$B/install"; : > "$B/install/local_setup.bash"\n', rc="FAKE_BUILD_RC"), encoding="utf-8")
    (s / "headless_gap4.sh").write_text(_STUB_STEP.format(name="headless", extra=headless_extra, rc="FAKE_HEADLESS_RC"),
                                        encoding="utf-8")
    (s / "run_gap4.sh").write_text(_STUB_STEP.format(name="run_gap4", extra="", rc="FAKE_RUN_RC"), encoding="utf-8")
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()
    (fake_bin / "python3").write_text('#!/bin/sh\nexit ${FAKE_PYTEST_RC:-0}\n', encoding="utf-8")
    (fake_bin / "python3").chmod(0o755)
    git = ["git", "-C", str(w), "-c", "user.email=t@t", "-c", "user.name=t"]
    subprocess.run(["git", "init", "-q", str(w)], check=True)
    subprocess.run(git + ["add", "-A"], check=True)
    subprocess.run(git + ["commit", "-qm", "c"], check=True)
    b = tmp_path / "B"
    env = dict(os.environ, PATH=f"{fake_bin}:{os.environ['PATH']}", B=str(b), L=str(tmp_path / "L"),
               HR=str(tmp_path / "HR"), HEAVY=str(tmp_path / "heavy.lock"), GZLOCK=str(tmp_path / "gz.lock"),
               FAKE_LOG=str(tmp_path / "steps.log"))
    for k in ("PRE_ONLY", "GZ_ONLY"):
        env.pop(k, None)
    head = subprocess.run(git + ["rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    return {"w": w, "chain": s / "chain_gap4.sh", "b": b, "env": env, "git": git, "head": head,
            "log": tmp_path / "steps.log"}


def _run_chain(t: dict, **extra) -> tuple[int, list[str]]:
    t["log"].unlink(missing_ok=True)
    p = subprocess.run(["bash", str(t["chain"]), "--corner"], env=dict(t["env"], **extra), capture_output=True,
                       text=True, timeout=60)
    steps = t["log"].read_text().split() if t["log"].exists() else []
    return p.returncode, steps


@pytest.mark.skipif(sys.platform == "win32", reason="bash · flock 필요(WSL에서 돈다)")
def test_chain_pre_only_then_gz_only_runs_each_part_once(tmp_path):
    t = _chain_tree(tmp_path)
    rc, steps = _run_chain(t, PRE_ONLY="1")
    assert rc == 0 and steps == ["build", "headless"]  # 판은 돌지 않는다
    assert (t["b"] / "pre_ok.txt").read_text().split() == [t["head"], "fw_gap4_corner_1211"]
    rc, steps = _run_chain(t, GZ_ONLY="1")
    assert rc == 0 and steps == ["run_gap4"]  # 빌드 · 시험은 다시 하지 않는다


@pytest.mark.skipif(sys.platform == "win32", reason="bash · flock 필요(WSL에서 돈다)")
@pytest.mark.parametrize("fail", ["FAKE_PYTEST_RC", "FAKE_HEADLESS_RC"])
def test_chain_pre_only_failure_leaves_no_pass_record(tmp_path, fail):
    t = _chain_tree(tmp_path)
    t["b"].mkdir()
    (t["b"] / "pre_ok.txt").write_text(f"{t['head']} fw_gap4_corner_1211\n")  # 앞선 통과 기록
    rc, steps = _run_chain(t, PRE_ONLY="1", **{fail: "1"})
    assert rc != 0 and not (t["b"] / "pre_ok.txt").exists()
    assert steps == (["build"] if fail == "FAKE_PYTEST_RC" else ["build", "headless"])  # 그 단계에서 멈췄다
    rc, steps = _run_chain(t, GZ_ONLY="1")
    assert rc != 0 and "run_gap4" not in steps


@pytest.mark.skipif(sys.platform == "win32", reason="bash · flock 필요(WSL에서 돈다)")
def test_chain_gz_only_refuses_without_a_matching_record_or_with_a_dirty_tree(tmp_path):
    t = _chain_tree(tmp_path)
    rc, steps = _run_chain(t, GZ_ONLY="1")
    assert rc != 0 and steps == []
    t["b"].mkdir(exist_ok=True)
    (t["b"] / "pre_ok.txt").write_text("0" * 40 + " fw_gap4_corner_1211\n")  # 다른 커밋
    rc, steps = _run_chain(t, GZ_ONLY="1")
    assert rc != 0 and steps == []
    (t["b"] / "pre_ok.txt").write_text(f"{t['head']} fw_gap4_1210\n")  # 다른 계획
    rc, steps = _run_chain(t, GZ_ONLY="1")
    assert rc != 0 and steps == []
    (t["b"] / "pre_ok.txt").write_text(f"{t['head']} fw_gap4_corner_1211\n")
    (t["w"] / "results" / "d" / "f" / "scripts" / "run_gap4.sh").write_text("#!/bin/sh\nexit 0\n# changed\n")
    rc, steps = _run_chain(t, GZ_ONLY="1")
    assert rc != 0 and steps == []  # 지금 트리가 더럽다


@pytest.mark.skipif(sys.platform == "win32", reason="bash · flock 필요(WSL에서 돈다)")
def test_chain_refuses_both_modes_and_an_uncleared_record(tmp_path):
    t = _chain_tree(tmp_path)
    rc, steps = _run_chain(t, PRE_ONLY="1", GZ_ONLY="1")
    assert rc == 2 and steps == []
    t["b"].mkdir()
    (t["b"] / ".chain.lock").touch()
    (t["b"] / "pre_ok.txt").write_text(f"{t['head']} fw_gap4_corner_1211\n")
    t["b"].chmod(0o555)  # pre_ok.txt를 지울 수 없다
    try:
        rc, steps = _run_chain(t, PRE_ONLY="1")
    finally:
        t["b"].chmod(0o755)
    assert rc != 0 and steps == []  # 지우지 못하면 빌드하지 않는다


@pytest.mark.skipif(sys.platform == "win32", reason="bash · flock 필요(WSL에서 돈다)")
def test_chain_pre_only_writes_no_record_when_head_moved_during_the_run(tmp_path):
    t = _chain_tree(tmp_path, headless_extra='git -C "$W_REPO" -c user.email=t@t -c user.name=t commit -q --allow-empty -m moved\n')
    rc, steps = _run_chain(t, PRE_ONLY="1", W_REPO=str(t["w"]))
    assert steps == ["build", "headless"] and rc != 0 and not (t["b"] / "pre_ok.txt").exists()


@pytest.mark.skipif(sys.platform == "win32", reason="bash · flock 필요(WSL에서 돈다)")
def test_chain_pre_only_writes_no_record_when_the_tree_got_dirty_during_the_run(tmp_path):
    t = _chain_tree(tmp_path, headless_extra='echo "# x" >> "$W_REPO/results/d/f/scripts/run_gap4.sh"\n')
    rc, steps = _run_chain(t, PRE_ONLY="1", W_REPO=str(t["w"]))
    assert steps == ["build", "headless"] and rc != 0 and not (t["b"] / "pre_ok.txt").exists()
