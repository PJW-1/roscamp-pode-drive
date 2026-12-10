"""watch_run.sh(판 도중 감시)를 가짜 ros2 · 가짜 meminfo로 시험한다: 파라미터 읽기가 막혀도 메모리 검사는 간격마다 돈다."""
import os
import subprocess
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
WATCH = HERE / "watch_run.sh"


def fake_ros2(tmp: Path, body: str) -> Path:
    p = tmp / "ros2"
    p.write_text(f"#!/usr/bin/env bash\necho call >> {tmp}/ros2_calls\n{body}\n")
    p.chmod(0o755)
    return p


def meminfo(tmp: Path, mb: int) -> Path:
    p = tmp / "meminfo"
    p.write_text(f"MemTotal: 16000000 kB\nMemAvailable: {mb * 1024} kB\n")
    return p


def launch(seconds: int) -> subprocess.Popen:
    # run_gap4.sh처럼 자기 프로세스 무리로 띄운 '판'
    return subprocess.Popen(["sleep", str(seconds)], start_new_session=True)


def watch(tmp: Path, lp: subprocess.Popen, ros2: Path, interval="1", mem_min="1500", **env):
    out = tmp / "out"
    out.mkdir(exist_ok=True)
    e = dict(os.environ, ROS2=str(ros2), NVIDIA_SMI="true", PARAM_AFTER_S="0",
             GPU_AFTER_S="0", MEMINFO=str(tmp / "meminfo"), STOP_WAIT_S="2")
    e.update(env)
    return subprocess.run(["bash", str(WATCH), str(lp.pid), str(out), str(int(time.time())), "t1", interval, mem_min],
                          env=e, capture_output=True, text=True, timeout=60)


def fake_gpu(tmp: Path, body: str) -> Path:
    p = tmp / "nvidia-smi"
    p.write_text(f"#!/usr/bin/env bash\n{body}\n")
    p.chmod(0o755)
    return p


def leftovers(*marks):
    ps = subprocess.run(["ps", "-eo", "args"], capture_output=True, text=True).stdout.splitlines()
    return [ln for ln in ps if any(m in ln for m in marks) and "pytest" not in ln]


def rows(tmp: Path):
    lines = (tmp / "out" / "mem.txt").read_text().splitlines()[1:]
    return [int(ln.split()[0]) for ln in lines]


def test_memory_is_checked_every_interval_while_the_parameter_read_blocks(tmp_path):
    meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, "sleep 30")
    lp = launch(8)
    t0 = time.time()
    watch(tmp_path, lp, ros2)
    lp.wait(timeout=10)
    el = rows(tmp_path)
    assert len(el) >= 6
    assert max(b - a for a, b in zip(el, el[1:])) <= 2
    # 판이 끝나면 막힌 읽기를 기다리지 않고 끝나며, 읽기 프로세스도 남기지 않는다
    assert time.time() - t0 < 15
    left = subprocess.run(["pgrep", "-f", str(ros2)], capture_output=True, text=True).stdout.split()
    assert left == []
    assert not (tmp_path / "out" / "MEMSTOP").exists()


def test_memstop_fires_while_the_parameter_read_blocks(tmp_path):
    mi = meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, "sleep 30")
    lp = launch(40)
    t0 = time.time()
    import threading
    threading.Timer(3.0, lambda: mi.write_text("MemAvailable: 1024000 kB\n")).start()
    r = watch(tmp_path, lp, ros2)
    assert (tmp_path / "out" / "MEMSTOP").exists(), r.stdout + r.stderr
    # 메모리가 떨어진 지 몇 초 안에 판을 멈춘다(읽기 30 s를 기다리지 않음)
    assert time.time() - t0 < 12
    assert lp.wait(timeout=10) is not None


def test_parameter_values_are_kept_once_read(tmp_path):
    meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, 'echo "Double value is: 0.04"')
    lp = launch(5)
    watch(tmp_path, lp, ros2)
    lp.wait(timeout=10)
    txt = (tmp_path / "out" / "params_live.txt").read_text()
    assert "target_gap Double value is: 0.04" in txt and "update_min_d Double value is: 0.04" in txt
    # 두 값(목표 틈, update_min_d)을 한 번씩만 읽는다
    assert len((tmp_path / "ros2_calls").read_text().split()) == 2


def test_memory_is_checked_on_time_while_the_gpu_record_blocks(tmp_path):
    mi = meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, 'echo "Double value is: 0.04"')
    gpu = fake_gpu(tmp_path, "sleep 29.3")
    lp = launch(40)
    t0 = time.time()
    import threading
    threading.Timer(4.0, lambda: mi.write_text("MemAvailable: 1024000 kB\n")).start()
    watch(tmp_path, lp, ros2, NVIDIA_SMI=str(gpu))
    el = rows(tmp_path)
    assert max(b - a for a, b in zip(el, el[1:])) <= 2
    assert (tmp_path / "out" / "MEMSTOP").exists()
    assert time.time() - t0 < 12
    lp.wait(timeout=10)
    assert leftovers("sleep 29.3") == []


def test_the_memory_threshold_comes_from_the_argument(tmp_path):
    meminfo(tmp_path, 2000)
    ros2 = fake_ros2(tmp_path, 'echo "Double value is: 0.04"')
    lp = launch(3)
    watch(tmp_path, lp, ros2, mem_min="1500")
    lp.wait(timeout=10)
    assert not (tmp_path / "out" / "MEMSTOP").exists()
    lp = launch(30)
    watch(tmp_path, lp, ros2, mem_min="2001")
    assert (tmp_path / "out" / "MEMSTOP").exists()
    assert lp.wait(timeout=10) is not None
    head = (tmp_path / "out" / "mem.txt").read_text().splitlines()[0]
    assert "interval_s 1" in head and "mem_min_mb 2001" in head


def test_missing_or_bad_criteria_arguments_are_refused(tmp_path):
    meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, "true")
    for interval, mem_min in (("", "1500"), ("1", ""), ("0", "1500"), ("x", "1500"), ("1", "-5")):
        lp = launch(2)
        r = watch(tmp_path, lp, ros2, interval=interval, mem_min=mem_min)
        assert r.returncode != 0, (interval, mem_min)
        lp.wait(timeout=10)


def test_a_watcher_stopped_by_a_signal_leaves_no_reader(tmp_path):
    meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, "sleep 28.7")
    gpu = fake_gpu(tmp_path, "sleep 27.9")
    lp = launch(40)
    out = tmp_path / "out"
    out.mkdir()
    e = dict(os.environ, ROS2=str(ros2), NVIDIA_SMI=str(gpu), PARAM_AFTER_S="0", GPU_AFTER_S="0",
             MEMINFO=str(tmp_path / "meminfo"), STOP_WAIT_S="2")
    w = subprocess.Popen(["bash", str(WATCH), str(lp.pid), str(out), str(int(time.time())), "t1", "1", "1500"],
                         env=e, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.5)
    w.terminate()
    assert w.wait(timeout=5) != 0
    time.sleep(1.5)
    assert leftovers("sleep 28.7", "sleep 27.9") == []
    os.killpg(lp.pid, 9)
    lp.wait(timeout=5)


def test_a_failed_read_is_retried(tmp_path):
    meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, 'echo "Node not found"')
    lp = launch(5)
    watch(tmp_path, lp, ros2)
    lp.wait(timeout=10)
    assert len((tmp_path / "ros2_calls").read_text().split()) >= 4
    assert "Double value is" not in (tmp_path / "out" / "params_live.txt").read_text()


def test_checks_keep_the_interval_on_a_monotonic_deadline(tmp_path):
    meminfo(tmp_path, 8000)
    ros2 = fake_ros2(tmp_path, 'echo "Double value is: 0.04"')
    lp = launch(6)
    watch(tmp_path, lp, ros2)
    lp.wait(timeout=10)
    lines = (tmp_path / "out" / "mem.txt").read_text().splitlines()
    assert "mono_s" in lines[0]
    mono = [float(ln.split()[4]) for ln in lines[1:]]
    gaps = [b - a for a, b in zip(mono, mono[1:])]
    # 정수 초 반올림으로 간격이 늘지 않는다(간격 1 s + 작업 여유)
    assert len(mono) >= 5 and max(gaps) <= 1.15, gaps


def test_a_bad_run_pgid_is_refused(tmp_path):
    meminfo(tmp_path, 8000)
    out = tmp_path / "out"
    out.mkdir()
    for pg in ("0", "1", "x", "-5", ""):
        r = subprocess.run(["bash", str(WATCH), pg, str(out), str(int(time.time())), "t1", "1", "1500"],
                           capture_output=True, text=True, timeout=20)
        assert r.returncode == 2, pg
