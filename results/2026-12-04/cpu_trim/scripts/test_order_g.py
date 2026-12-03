"""order_g.sh(12-04 사본) 시험. DRY=1(명령만 찍음)로 로봇 · PC에 보낼 명령을 본다. ssh는 하지 않는다."""
import os
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
OPTS = ("SSH_MUX", "WATCH_S", "BAG", "BAG_LEAN", "CPU_LOG", "CTL", "RVIZ", "OVER_SLOW_STOP", "TAG", "NS")

# 원본(exp/mppi-0b6-2026-12-03 642a6ac2)을 DRY=1로 돌렸을 때 로봇에 보내는 명령(옵션 없음)
ORIG_ROBOT = [
    "[robot] vcgencmd get_throttled; vcgencmd measure_temp",
    "[robot] rm -f logs/cpu_t1.pid logs/top_t1.pid",
    "[robot] BAG_MPPI_G=1 BAG_MPPI_DIAG=1 ./bag_record.sh start pode2 t1",
    "[robot] setsid env --default-signal=INT python3 cpu_log.py --out logs/cpu_t1.csv --interval 1 --all --split"
    " --match component_container --match pode_fsm > logs/cpu_t1.log 2>&1 < /dev/null &",
    "[robot] setsid top -b -d 1 -w 512 > logs/top_t1.txt 2>&1 < /dev/null &",
    "[robot] DOCK_STUB=1 MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708",
    "[robot] grep 'MPPI G on' 최신 launch 로그",
    "[robot] 15 s마다 vcgencmd get_throttled, launch 로그 over_slow",
    "[robot] ./stop.sh",
    "[robot] [ -s logs/cpu_t1.pid ] || exit 0; pid=$(cat logs/cpu_t1.pid); kill -INT $pid 2> /dev/null",
    "[robot] [ -s logs/top_t1.pid ] && kill $(cat logs/top_t1.pid) 2> /dev/null",
    "[robot] ./bag_record.sh stop",
    "[robot] vcgencmd get_throttled; vcgencmd measure_temp",
]


def _dry(**opts):
    env = {k: v for k, v in os.environ.items() if k not in OPTS}
    env.update(DRY="1", TAG="t1", **opts)
    return subprocess.run(["bash", str(HERE / "order_g.sh")], capture_output=True, text=True, env=env,
                          timeout=30)


def _robot(out):
    # "throttle 시작: [robot] ..." 줄도 로봇 명령으로 센다
    return [line[line.index("[robot]"):].rstrip() for line in out.splitlines() if "[robot]" in line]


def test_default_sends_the_same_robot_commands_as_the_original():
    run = _dry()
    assert run.returncode == 0, run.stdout + run.stderr
    assert _robot(run.stdout) == ORIG_ROBOT
    assert "CPU 옵션" not in run.stdout
    assert f"python3 {HERE}/g_valid.py --run" in run.stdout
    assert "logs/cpu_t1.* " in run.stdout  # cpu 기록도 가져온다


@pytest.mark.parametrize("opts", [{"BAG_LEAN": "0", "CPU_LOG": "1"}, {"SSH_MUX": "0", "WATCH_S": "15"}])
def test_explicit_defaults_change_nothing(opts):
    assert _dry(**opts).stdout == _dry().stdout


def test_lean_bag_changes_only_the_bag_start():
    run = _dry(BAG_LEAN="1")
    assert run.returncode == 0, run.stdout + run.stderr
    got = _robot(run.stdout)
    want = [x.replace("BAG_MPPI_G=1 BAG_MPPI_DIAG=1", "BAG_MPPI_G=1 BAG_LEAN=1") for x in ORIG_ROBOT]
    assert got == want
    assert "CPU 옵션: SSH_MUX=0 WATCH_S=15 BAG_LEAN=1 CPU_LOG=1" in run.stdout


def test_cpu_log_off_drops_only_the_cpu_log_commands():
    run = _dry(CPU_LOG="0")
    assert run.returncode == 0, run.stdout + run.stderr
    assert _robot(run.stdout) == [x for x in ORIG_ROBOT if "cpu_log.py" not in x and "logs/cpu_t1.pid ]" not in x]
    assert "logs/cpu_t1." not in run.stdout.replace("rm -f logs/cpu_t1.pid", "")
    assert "logs/top_t1.txt" in run.stdout


def test_watch_interval_reaches_the_watch_loop():
    run = _dry(WATCH_S="7", SSH_MUX="1")
    assert run.returncode == 0
    assert "[robot] 7 s마다 vcgencmd get_throttled, launch 로그 over_slow" in run.stdout
    assert "CPU 옵션: SSH_MUX=1 WATCH_S=7 BAG_LEAN=0 CPU_LOG=1" in run.stdout


@pytest.mark.parametrize("opts,msg", [({"BAG_LEAN": "2"}, "bad BAG_LEAN"), ({"CPU_LOG": "x"}, "bad CPU_LOG"),
                                      ({"BAG": "0", "BAG_LEAN": "1"}, "BAG_LEAN=1 needs BAG=1"),
                                      ({"WATCH_S": "20"}, "bad WATCH_S")])
def test_bad_values_are_refused_before_anything_runs(opts, msg):
    run = _dry(**opts)
    assert run.returncode == 2 and msg in run.stdout
    assert "[robot]" not in run.stdout


# 원본(642a6ac2)의 stop_run() · health_watch() 본문(함수 머리부터 닫는 } 줄까지)의 sha256.
# 쓰로틀 · over_slow · 감시 실패 세 번에 멈추는 코드가 원본과 한 글자도 다르지 않음을 지킨다
ORIG_WATCH_SHA256 = "61a8c5bf5a1c0703b8ca83d6a498a7608e709941e1404fc6c8e62e79c92da567"


def _block(text, head):
    lines = text.splitlines(keepends=True)
    start = next(i for i, x in enumerate(lines) if x.startswith(head))
    end = next(i for i in range(start, len(lines)) if lines[i].startswith("}"))
    return "".join(lines[start:end + 1])


def test_the_watch_and_stop_code_is_the_original():
    import hashlib
    text = (HERE / "order_g.sh").read_text(encoding="utf-8")
    body = _block(text, "stop_run()") + _block(text, "health_watch()")
    assert hashlib.sha256(body.encode("utf-8")).hexdigest() == ORIG_WATCH_SHA256
