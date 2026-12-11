"""run_tuck.sh 실행기 시험(Gazebo · ROS 없이, 판 전 검토 뒤 고침). python3 -m pytest -q test_run_tuck.py
TUCK_HOOK으로 잠금 · 빌드 · 환경 확인을 끄고 판(one) · 검사(JUDGE) · 분석(SPINS)을 가짜로 바꾼다.
가짜 판은 n번째 launch마다 FAKE/launch_<n>.json(검사 끝 코드 · 출력 · 분석 실패 여부)을 판 폴더에 fake.json으로 둔다."""
import json
import os
import shutil
import uuid
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
RUNNER = HERE / "run_tuck.sh"
pytestmark = pytest.mark.skipif(shutil.which("bash") is None or sys.platform == "win32", reason="bash(WSL)에서만")

HOOK = r'''
heavy_check() { :; }; slot_ok() { :; }; need_build() { :; }; guard_on() { :; }; ros_env() { :; }; band_ok() { :; }
gz_guard_post() { :; }
one() {  # 가짜 판: launch 수를 세고 그 차례의 장면 파일을 둔다
  local n; n=$(( $(cat "$FAKE/launches" 2>/dev/null || echo 0) + 1 )); echo "$n" > "$FAKE/launches"
  rm -rf "$1"; mkdir -p "$1"; echo "[$(basename "$1")] start fake" > "$1/run_meta.txt"
  cp "$FAKE/launch_$n.json" "$1/fake.json"
}
JUDGE=$FAKE/judge.py
SPINS=$FAKE/spins.py
[ -n "${FAKE_TCHECK:-}" ] && TCHECK=$FAKE_TCHECK
'''
JUDGE = r'''import json, sys
f = json.load(open(sys.argv[2] + "/fake.json"))
print(f["out"]); sys.exit(f["rc"])
'''
SPINS = r'''import json, os, sys
if "--md" in sys.argv:  # 통합 표: 넣은 판 json을 적어 둔다
    open(os.environ["FAKE"] + "/table_inputs", "w").write("\n".join(sys.argv[1:sys.argv.index("--md")]))
    sys.exit(0)
run = sys.argv[1]
f = json.load(open(run + "/fake.json"))
if f.get("fail_analysis"): sys.exit(1)
json.dump([{"scene": "장면 생김"}], open(sys.argv[sys.argv.index("--json") + 1], "w"))
for name in ("scene.txt", "DONE"):  # 쓰기 실패를 흉내: 그 이름으로 폴더를 만들어 둔다
    if f.get("block_" + name): os.mkdir(run + "/" + name)
'''
BAD_SAME = r'''#!/usr/bin/env python3
import subprocess, sys
if sys.argv[1] == "same": sys.exit(2)
sys.exit(subprocess.call([sys.executable, TC] + sys.argv[1:]))
'''


def check_out(*why):
    return json.dumps({"run": "x", "invalid": list(why)})


VALID = {"rc": 0, "out": check_out()}
RTF = "real-time factor {} (< 0.9 or missing)"


@pytest.fixture
def env(tmp_path):
    fake = tmp_path / "fake"
    fake.mkdir()
    (fake / "hook.sh").write_text(HOOK)
    (fake / "judge.py").write_text(JUDGE)
    (fake / "spins.py").write_text(SPINS)
    e = dict(os.environ, R=str(tmp_path / "r"), FAKE=str(fake), TUCK_HOOK=str(fake / "hook.sh"))
    return fake, e


def launches(fake, *scenes):
    for n, s in enumerate(scenes, 1):
        (fake / f"launch_{n}.json").write_text(json.dumps(s))


def run(e, *args):
    return subprocess.run(["bash", str(RUNNER), *args], env=e, capture_output=True, text=True, timeout=60)


def count(fake):
    p = fake / "launches"
    return int(p.read_text()) if p.exists() else 0


def test_a_valid_run_gets_valid_then_a_tagged_done(env, tmp_path):
    fake, e = env
    launches(fake, VALID)
    p = run(e, "1")
    d = tmp_path / "r/tuck/1_tuck"
    assert p.returncode == 0, p.stdout + p.stderr
    assert (d / "VALID").exists() and (d / "scene.txt").read_text().strip() == "장면 생김"
    assert (d / "DONE").read_text().splitlines()[0] == "run_tuck analysis v2"
    assert run(e, "1").returncode == 0 and count(fake) == 1  # 끝난 판은 건너뛴다


def test_a_failed_analysis_exits_5_and_the_rerun_only_analyses(env, tmp_path):
    fake, e = env
    launches(fake, dict(VALID, fail_analysis=True))
    p = run(e, "1")
    d = tmp_path / "r/tuck/1_tuck"
    assert p.returncode == 5, p.stdout + p.stderr
    assert (d / "VALID").exists() and not (d / "DONE").exists()
    (d / "fake.json").write_text(json.dumps(VALID))  # 분석 도구를 고쳤다고 친다
    p = run(e, "1")
    assert p.returncode == 0, p.stdout + p.stderr
    assert count(fake) == 1 and (d / "DONE").exists()  # 판은 다시 돌지 않았다


def test_an_old_untagged_done_is_not_taken_as_finished(env, tmp_path):
    fake, e = env
    launches(fake, VALID)
    d = tmp_path / "r/tuck/1_tuck"
    d.mkdir(parents=True)
    (d / "DONE").write_text("2026-12-11T20:00:00+09:00\n")  # 분석 전에 DONE을 쓰던 옛 실행기의 표지
    p = run(e, "1")
    assert p.returncode == 0, p.stdout + p.stderr
    assert count(fake) == 1 and (d / "DONE").read_text().startswith("run_tuck analysis v2")


def test_analysis_failure_outranks_undetermined(env):
    fake, e = env
    launches(fake, dict(VALID, fail_analysis=True),                    # 1번 판: 분석 실패(5)
             {"rc": 3, "out": check_out("MEMSTOP")},                    # 2번 판: 까닭이 다른 무효 두 번(3)
             {"rc": 3, "out": check_out("no fleet_record.jsonl")})
    p = run(e, "2")
    assert p.returncode == 5, p.stdout + p.stderr
    assert count(fake) == 3


def test_the_same_kind_twice_stops_with_4(env):
    fake, e = env
    launches(fake, {"rc": 3, "out": check_out("MEMSTOP", RTF.format(0.85))}, {"rc": 3, "out": check_out(RTF.format(None))})
    p = run(e, "2")
    assert p.returncode == 4, p.stdout + p.stderr
    assert count(fake) == 2  # 2번 판으로 가지 않았다


def test_a_broken_check_twice_stops_with_4(env):
    fake, e = env
    launches(fake, {"rc": 1, "out": ""}, {"rc": 1, "out": "Traceback"})
    assert run(e, "1").returncode == 4


def test_a_failing_compare_stops_instead_of_counting_as_different(env):
    fake, e = env
    shutil.copy(HERE / "tuck_check.py", fake / "tc.py")
    (fake / "bad_tcheck.py").write_text(BAD_SAME.replace("TC]", repr(str(fake / "tc.py")) + "]"))
    e["FAKE_TCHECK"] = str(fake / "bad_tcheck.py")
    launches(fake, {"rc": 3, "out": check_out("MEMSTOP")}, {"rc": 3, "out": check_out("no fleet_record.jsonl")})
    p = run(e, "1")
    assert p.returncode == 4, p.stdout + p.stderr


# ---- 판 전 검토 뒤 고침, 셋째 ----

def test_a_hook_with_a_real_result_root_is_refused(env):
    fake, e = env
    launches(fake, VALID)
    real = Path.home() / "gz_runs" / f"tuck_hook_refuse_{uuid.uuid4().hex[:8]}"
    try:
        p = run(dict(e, R=str(real)), "1")
        assert p.returncode == 1, p.stdout + p.stderr
        assert count(fake) == 0 and not real.exists()
    finally:
        shutil.rmtree(real, ignore_errors=True)


def test_a_hook_without_a_result_root_is_refused(env):
    fake, e = env
    launches(fake, VALID)
    e.pop("R")
    p = run(e, "1")  # 결과 뿌리를 주지 않으면 기본값(~/gz_runs/ngc1211_tuck)이라 거부
    assert p.returncode == 1 and count(fake) == 0, p.stdout + p.stderr


@pytest.mark.parametrize("name", ["scene.txt", "DONE"])
def test_a_failed_scene_or_done_write_is_an_analysis_failure(env, name):
    fake, e = env
    launches(fake, dict(VALID, **{"block_" + name: True}))
    p = run(e, "1")
    assert p.returncode == 5, p.stdout + p.stderr


def test_a_failed_reanalysis_leaves_no_old_result_in_the_table(env, tmp_path):
    fake, e = env
    d = tmp_path / "r/tuck/1_tuck"
    d.mkdir(parents=True)
    (d / "VALID").write_text("x\n")
    (d / "clean_tuck.json").write_text(json.dumps([{"scene": "옛 판정"}]))
    (d / "scene.txt").write_text("옛 판정\n")
    (d / "fake.json").write_text(json.dumps(dict(VALID, fail_analysis=True)))
    p = run(e, "1")
    assert p.returncode == 5, p.stdout + p.stderr
    assert not (d / "clean_tuck.json").exists() and not (d / "scene.txt").exists()
    table = fake / "table_inputs"
    assert not table.exists() or str(d) not in table.read_text()
    assert "옛 판정" not in p.stdout


@pytest.mark.parametrize("empty", ["clean_tuck.json", "scene.txt"])
def test_a_tagged_done_with_an_empty_result_is_not_finished(env, tmp_path, empty):
    fake, e = env
    d = tmp_path / "r/tuck/1_tuck"
    d.mkdir(parents=True)
    (d / "VALID").write_text("x\n")
    (d / "fake.json").write_text(json.dumps(VALID))
    (d / "DONE").write_text("run_tuck analysis v2\nt\np\n")
    (d / "clean_tuck.json").write_text(json.dumps([{"scene": "장면 생김"}]))
    (d / "scene.txt").write_text("장면 생김\n")
    (d / empty).write_text("")
    p = run(e, "1")
    assert p.returncode == 0, p.stdout + p.stderr
    assert "analysis only" in p.stdout and count(fake) == 0
    assert (d / empty).stat().st_size > 0
