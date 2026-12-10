"""scripts/order_g.sh 시험. 로봇 · ROS 없이 미리 돌리기(DRY=1)의 명령 순서와, 떼어 낸 감시 함수의 동작을 본다.
  python3 -m pytest -q results/2026-12-03/mppi_0b6/real_plan/test_order_g.py
"""
import os
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / "scripts" / "order_g.sh"


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


def _at(lines, text):
    hits = [i for i, line in enumerate(lines) if text in line]
    assert hits, text
    return hits[0]


def test_dry_run_order_bag_start_checks_select_fleet_then_stop():
    run, lines = _dry()
    assert run.returncode == 0, run.stdout + run.stderr
    order = ["bag_record.sh start pode2 1203_g_order", "DOCK_STUB=1 MPPI_G=1 ./start.sh pode2 0.12 0.10 1.5708",
             "default_nav_to_pose_bt_xml", "controller_selector std_msgs/msg/String {data: FollowPathMPPI_G}",
             "지켜봄: ros2 topic echo --once", "ros2 launch iponic_bringup pc.launch.py",
             "manage_nodes", "./stop.sh", "bag_record.sh stop", "scp"]
    at = [_at(lines, text) for text in order]
    assert at == sorted(at), list(zip(order, at))


def test_cleanup_stops_the_robot_before_anything_slow():
    # 정리는 PAUSE(10 s 제한) 다음 바로 stop.sh다. selector 되돌림을 기다리지 않는다(스택을 내리면 기본 RPP로 돌아온다)
    _, lines = _dry()
    down = lines[_at(lines, "== 내리는 중"):]
    assert "timeout 10 ros2 service call" in down[1] and "manage_nodes" in down[1]
    assert "./stop.sh" in down[2]
    assert not any("controller_selector" in line for line in down)


def test_selector_waits_for_the_tree_subscriber():
    src = SCRIPT.read_text()
    line = next(l for l in src.splitlines() if "ros2 topic pub" in l and "echo" not in l)
    assert "--once -w 1" in line and "transient_local" in line


def _fn(src, name):
    start = src.index(f"{name}() {{")
    return src[start:src.index("\n}\n", start) + 3]


def _watch(tmp_path, th, over, stop):
    # health_watch · stop_run을 떼어 가짜 로봇 답으로 돌린다. 답이 떨어지면 빈 답이 이어진다
    src = SCRIPT.read_text()
    fleet = subprocess.Popen(["sleep", "30"])
    main = subprocess.Popen(["sleep", "30"])
    (tmp_path / "th").write_text("".join(f"throttled={v}\n" if v else "\n" for v in th))
    (tmp_path / "over").write_text("".join(f"{v}\n" for v in over))
    (tmp_path / "n").write_text("0\n")
    (tmp_path / ".fleet_t.pid").write_text(f"{fleet.pid}\n")
    harness = f"""set -u
runs={tmp_path}; TAG=t; MAIN={main.pid}; OVER_SLOW_STOP={stop}; WATCH_S=15
say() {{ echo "$*" >> "$runs/say"; }}
sleep() {{ command sleep 0.02; }}
rs() {{
  local k
  case $1 in
    *get_throttled*) k=$(( $(cat "$runs/n") + 1 )); echo "$k" > "$runs/n"; sed -n "${{k}}p" "$runs/th" ;;
    *) sed -n "$(cat "$runs/n")p" "$runs/over" ;;
  esac
}}
{_fn(src, "stop_run")}
{_fn(src, "health_watch")}
health_watch
"""
    try:
        run = subprocess.run(["bash", "-c", harness], capture_output=True, text=True, timeout=20)
        assert run.returncode == 0, run.stderr
        codes = []
        for proc in (fleet, main):
            try:
                codes.append(proc.wait(timeout=1))
            except subprocess.TimeoutExpired:
                codes.append(None)
    finally:
        for proc in (fleet, main):
            proc.kill()
    said = (tmp_path / "say").read_text().splitlines() if (tmp_path / "say").exists() else []
    return codes, said, int((tmp_path / "n").read_text())


def test_watch_stops_fleet_and_main_on_over_slow(tmp_path):
    # 관제 launch와 본 스크립트에만 INT를 보낸다(프로세스 그룹 전체가 아니다)
    codes, said, rounds = _watch(tmp_path, ["0x0", "0x0", "0x0"], [0, 2, 2], stop=1)
    assert codes == [-2, -2] and rounds == 2
    assert said == ["멈춤: MPPI 호출이 50 ms를 넘었다(over_slow 창 2개)"]
    assert "kill -INT 0" not in SCRIPT.read_text()


def test_watch_logs_over_slow_once_and_goes_on_when_turned_off(tmp_path):
    # OVER_SLOW_STOP=0: 새 수마다 한 번만 적고 계속 간다. 그래도 쓰로틀 비트에는 멈춘다
    codes, said, rounds = _watch(tmp_path, ["0x0", "0x0", "0x0", "0x0", "0x50004"], [1, 1, 2, 2, 2], stop=0)
    assert said == ["기록: MPPI 호출이 50 ms를 넘었다(over_slow 창 1개). OVER_SLOW_STOP=0이라 계속 간다",
                    "기록: MPPI 호출이 50 ms를 넘었다(over_slow 창 2개). OVER_SLOW_STOP=0이라 계속 간다",
                    "멈춤: 지금 쓰로틀 비트가 켜졌다(0x50004)"]
    assert codes == [-2, -2] and rounds == 5


def test_watch_ignores_past_throttle_bits(tmp_path):
    # 0x50000은 지난 일 비트다. 지금 비트(0~3)만 멈춘다. 답이 떨어진 뒤 세 번째 빈 답에서 멈춘다
    codes, said, rounds = _watch(tmp_path, ["0x50000", "0x50000"], [0, 0], stop=1)
    assert said == ["멈춤: 감시가 로봇 답을 세 번 잇달아 받지 못했다"]
    assert codes == [-2, -2] and rounds == 5


def test_watch_stops_when_the_robot_stops_answering(tmp_path):
    # 한두 번 빈 답은 넘어가고, 답이 오면 다시 센다
    codes, said, rounds = _watch(tmp_path, ["", "", "0x0", "", "", ""], ["", "", 0, "", "", ""], stop=1)
    assert said == ["멈춤: 감시가 로봇 답을 세 번 잇달아 받지 못했다"]
    assert codes == [-2, -2] and rounds == 6


def test_watch_stops_on_over_slow_even_when_the_throttle_answer_is_empty(tmp_path):
    # 쓰로틀 답이 비어도 over_slow 답이 왔으면 그 자리에서 멈춘다
    codes, said, rounds = _watch(tmp_path, ["", "0x0"], [2, 2], stop=1)
    assert said == ["멈춤: MPPI 호출이 50 ms를 넘었다(over_slow 창 2개)"]
    assert codes == [-2, -2] and rounds == 1


def test_old_fleet_pid_file_is_removed_before_the_watch_starts():
    src = SCRIPT.read_text()
    assert src.index('else\n  rm -f "$runs/.fleet_$TAG.pid"\n') < src.index("health_watch &")


def test_throttle_is_checked_before_the_second_query():
    watch = _fn(SCRIPT.read_text(), "health_watch")
    assert watch.index("쓰로틀 비트") < watch.index("over_slow=[1-9]")


def test_exit_code_and_g_use_and_tree_are_checked():
    src = SCRIPT.read_text()
    assert 'exit "$frc"' in src
    # G의 compute_ms를 한 번도 못 봤으면 관제가 0으로 끝나도 실패로 끝낸다
    tail = src[src.index("frc=${PIPESTATUS[0]}"):]
    assert "frc=4" in tail and tail.index("frc=4") < tail.index('exit "$frc"')
    # 트리 조회가 실패하면(값 줄이 없으면) 진행하지 않는다
    assert 'grep -q "String value is:" <<<"$tree" || die' in src


def test_bad_values_are_refused():
    for extra in ({"DRY": "2"}, {"TAG": "a b"}, {"NS": "Pode2"}, {"RVIZ": "x"}, {"OVER_SLOW_STOP": ""}):
        run, _ = _dry(**extra)
        assert run.returncode == 2, extra


def test_over_slow_stop_can_be_turned_off_only_by_name():
    # 50 ms 초과에 멈추는 것은 기본이다. OVER_SLOW_STOP=0(사용자 결정)일 때만 적기만 하고 계속 간다. 쓰로틀 비트는 늘 멈춘다
    src = SCRIPT.read_text()
    assert "OVER_SLOW_STOP=${OVER_SLOW_STOP-1}" in src
    watch = _fn(src, "health_watch")
    assert 'if [ "$OVER_SLOW_STOP" = 1 ]; then' in watch
    throttle = next(l for l in watch.splitlines() if "쓰로틀 비트" in l)
    assert "stop_run" in throttle and "OVER_SLOW_STOP" not in throttle
    run, _ = _dry(OVER_SLOW_STOP="2")
    assert run.returncode == 2
    run, lines = _dry(OVER_SLOW_STOP="0")
    assert run.returncode == 0 and any("50 ms 초과에 멈추지 않는다" in line for line in lines)


def test_top_runs_beside_cpu_log_and_is_fetched():
    _, lines = _dry()
    start = _at(lines, "top -b -d 1 -w 512 > logs/top_1203_g_order.txt")
    assert _at(lines, "cpu_log.py") < start < _at(lines, "./start.sh pode2")
    down = lines[_at(lines, "== 내리는 중"):]
    assert any("logs/top_1203_g_order.pid" in line and "kill" in line for line in down)
    assert any("scp" in line and "top_1203_g_order.txt" in line for line in down)


def test_bag_off_run_records_no_robot_bag():
    run, lines = _dry(BAG="0", TAG="c2")
    assert run.returncode == 0, run.stdout + run.stderr
    assert not any("bag_record.sh" in line or "bags/c2" in line for line in lines)
    assert not any("timing_report.py" in line for line in lines)
    assert any("cpu_log.py" in line for line in lines) and any("top_c2.txt" in line for line in lines)
    # PC 쪽 compute_ms 기록은 bag을 꺼도 남긴다
    # 뒤에서 띄운 명령은 INT를 무시한 채 시작하므로 기본 동작으로 되돌려야 Ctrl+C 정리 때 꺼진다
    assert "setsid env --default-signal=INT ros2 bag record" in SCRIPT.read_text()
    assert any("ros2 bag record" in line and "pcbag_c2" in line and "FollowPathMPPI_G/compute_ms" in line for line in lines)


def test_rpp_run_uses_the_same_stack_and_selects_rpp():
    run, lines = _dry(CTL="RPP", TAG="c3")
    assert run.returncode == 0, run.stdout + run.stderr
    assert any("DOCK_STUB=1 MPPI_G=1 ./start.sh pode2" in line for line in lines)
    assert any("controller_selector std_msgs/msg/String {data: FollowPathGoal}" in line for line in lines)
    assert not any("data: FollowPathMPPI_G}" in line for line in lines)
    assert not any("ros2 topic echo --once /pode2/FollowPathMPPI_G/compute_ms" in line for line in lines)
    assert not any("timing_report.py" in line for line in lines)


def test_bad_bag_and_ctl_are_refused():
    for extra in ({"BAG": "2"}, {"BAG": ""}, {"CTL": "L1"}, {"CTL": ""}):
        run, _ = _dry(**extra)
        assert run.returncode == 2, extra


def test_cpu_log_takes_all_and_split_only_when_the_robot_has_them():
    # 로봇의 cpu_log.py가 옛 판이면(배포 전) 옛 방식으로 켠다. 미리 돌리기는 새 옵션을 보여 준다
    src = SCRIPT.read_text()
    assert "cpu_log.py --help 2>&1 | grep -q -- --all" in src
    _, lines = _dry()
    line = lines[_at(lines, "cpu_log.py --out")]
    assert "--interval 1 --all --split --match component_container" in line


def test_pc_bag_and_top_leftovers_are_handled():
    src = SCRIPT.read_text()
    # 같은 TAG의 PC bag 폴더가 있으면 시작하지 않고, 녹화기가 바로 죽으면 멈춘다
    assert '[ ! -e "$runs/pcbag_$TAG" ]' in src
    assert 'kill -0 "$pcbag" 2> /dev/null || die "PC 쪽 compute_ms 기록을 켜지 못했다' in src
    # INT에 안 꺼지면 TERM으로 끈다
    stop = next(l for l in src.splitlines() if 'kill -INT "$pcbag"' in l)
    assert 'kill -TERM "$pcbag"' in stop
    # TERM 뒤에도 꺼지기를 기다리고, 남아 있으면 알린다
    assert stop.index('kill -TERM "$pcbag"') < stop.index("PC 쪽 compute_ms 기록이 꺼지지 않았다")
    # 옛 top pid 파일은 기록을 켜기 전에(정리가 읽을 수 있기 전에) 지운다
    assert src.index("rm -f logs/cpu_$TAG.pid logs/top_$TAG.pid") < src.index("started=1")


def _rs_args(tmp_path, mux):
    # rs를 떼어 가짜 ssh로 돌려 넘어간 인자를 본다
    src = SCRIPT.read_text()
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "ssh").write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    (fake / "ssh").chmod(0o755)
    setup = "\n".join(l for l in src.splitlines() if l.startswith("mux=") or l.startswith('[ "$SSH_MUX" = 0 ]'))
    harness = f"set -u\nR=robot; DRY=0; SSH_MUX={mux}; HOME={tmp_path}\ndry() {{ false; }}\n{setup}\n{_fn(src, 'rs')}\nrs 'echo hi'\n"
    run = subprocess.run(["bash", "-c", harness], env={"PATH": f"{fake}:/usr/bin:/bin"}, capture_output=True, text=True, timeout=20)
    assert run.returncode == 0, run.stderr
    return run.stdout.splitlines()


def test_ssh_keeps_one_connection_only_when_asked(tmp_path):
    # 기본은 물을 때마다 새 접속(지금까지의 판과 같다). SSH_MUX=1이면 접속 하나를 계속 쓴다
    args = _rs_args(tmp_path, 0)
    assert "BatchMode=yes" in args and "robot" in args and not any("Control" in a for a in args)
    (tmp_path / "bin" / "ssh").unlink()
    (tmp_path / "bin").rmdir()
    args = _rs_args(tmp_path, 1)
    assert "ControlMaster=auto" in args and "ControlPersist=60" in args and any(a.startswith("ControlPath=") for a in args)
    assert "BatchMode=yes" in args and args[-1].endswith("echo hi")


def test_watch_interval_can_only_be_shortened():
    src = SCRIPT.read_text()
    assert "WATCH_S=${WATCH_S-15}" in src and 'while sleep "$WATCH_S"; do' in _fn(src, "health_watch")
    for extra in ({"WATCH_S": "16"}, {"WATCH_S": "4"}, {"WATCH_S": "x"}, {"WATCH_S": ""}, {"WATCH_S": "18446744073709551621"}, {"WATCH_S": "007"}, {"SSH_MUX": "2"}, {"SSH_MUX": ""}):
        run, _ = _dry(**extra)
        assert run.returncode == 2, extra
    run, lines = _dry(WATCH_S="7", SSH_MUX="1")
    assert run.returncode == 0 and any("7 s마다 vcgencmd" in line for line in lines)
    run, lines = _dry()
    assert any("15 s마다 vcgencmd" in line for line in lines)

