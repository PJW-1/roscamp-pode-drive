"""run_a3.sh 시험. 로봇 · ROS 없이: 미리 돌리기(DRY=1) 명령 순서, 가짜 ssh · ros2로 실제 흐름.
  python3 -m pytest -q results/2026-12-10/mppi_a3_real/scripts/test_run_a3.py
"""
import csv
import os
import re
import subprocess
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
SCRIPT = HERE / "run_a3.sh"
BLK = {"f": "FollowPathMPPI_G_settle_A3_e_f", "e": "FollowPathMPPI_G_settle_A3_e", "g": "FollowPathMPPI_G_settle_A3_e_f_g"}
ACC = {"f": "3.2", "e": "2.0", "g": "3.2"}
SHIM = {"f": "0.25", "e": "0.25", "g": "0.5"}
RPP = "FollowPathGoal"
LEG = re.compile(r"(?:\d\d:\d\d:\d\d )?구간 (\d+) 칸 (\S+) (\S+) (\S+) (\S+) (\S+) -> (\S+) ")
NAVFN_START = "[robot] MPPI_A3={v} ./start.sh pode2 0.12 0.10 1.5708 0.12"
LATTICE_START = ("[robot] MPPI_A3={v} PLANNER=lattice LATTICE_PRIM=r005 LATTICE_AE=off GLOBAL_FOOTPRINT=poly "
                 "GLOBAL_PAD=0.01 ./start.sh pode2 0.12 0.10 1.5708 0.12")
CELL_ORDER = {"navfn": ["rpp_navfn", "mppi_navfn"], "lattice": ["rpp_lattice", "mppi_lattice"],
              "all": ["rpp_navfn", "mppi_navfn", "rpp_lattice", "mppi_lattice"]}
TEMP_CELL = "[robot] vcgencmd measure_temp; vcgencmd get_throttled"


def _dry(**extra):
    env = {"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/tmp"), "DRY": "1", "MPPI_A3": "f", **extra}
    env = {k: v for k, v in env.items() if v is not None}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    return run, run.stdout.splitlines()


def _legs(lines):
    return [m.groups() for m in map(LEG.match, lines) if m]


def _at(lines, text, start=0):
    found = [i for i, ln in enumerate(lines) if i >= start and text in " ".join(ln.split())]
    assert found, text
    return found[0]


def test_script_parses():
    assert subprocess.run(["bash", "-n", str(SCRIPT)]).returncode == 0


def test_dry_run_touches_nothing_and_exits_zero():
    before = sorted(p.name for p in HERE.parent.rglob("*"))
    for cells in ("navfn", "lattice", "all"):
        run, lines = _dry(CELLS=cells)
        assert run.returncode == 0, run.stdout + run.stderr
        assert not [ln for ln in lines if ln.startswith(("ssh ", "scp "))]
    assert sorted(p.name for p in HERE.parent.rglob("*")) == before  # runs/ · robot/를 만들지 않는다


def test_bad_or_missing_mppi_a3_exits_2():
    for v in (None, "", "1", "F", "ef", "h"):
        run, _ = _dry(MPPI_A3=v)
        assert run.returncode == 2, v
        assert "bad MPPI_A3" in run.stdout, v


def test_bad_cells_exits_2():
    for c in ("both", "NAVFN", "rpp"):
        run, _ = _dry(CELLS=c)
        assert run.returncode == 2 and "bad CELLS" in run.stdout, c


def test_default_tag_names_cells_and_variant():
    for cells, v in (("navfn", "f"), ("lattice", "e"), ("all", "f")):
        _, lines = _dry(CELLS=cells, MPPI_A3=v)
        assert any(f"bag_record.sh start pode2 1210_{cells}_a3{v}" in ln for ln in lines)
    _, lines = _dry(CELLS=None)
    assert any("bag_record.sh start pode2 1210_navfn_a3f" in ln for ln in lines)


def test_temperature_check_comes_first():
    _, lines = _dry()
    cmds = [ln for ln in lines if ln.startswith(("[robot] ", "[pc] "))]
    assert cmds[0] == "[robot] vcgencmd measure_temp"


def test_bag_names_the_variant():
    for v in ("f", "e"):
        _, lines = _dry(MPPI_A3=v)
        assert f"[robot] BAG_MPPI_A3={v} BAG_IMU=1 ./bag_record.sh start pode2 1210_navfn_a3{v}" in lines


def test_launch_env_strings_and_one_launch_per_planner():
    for cells, want in (("navfn", [NAVFN_START]), ("lattice", [LATTICE_START]),
                        ("all", [NAVFN_START, LATTICE_START])):
        for v in ("f", "e"):
            _, lines = _dry(CELLS=cells, MPPI_A3=v)
            starts = [ln for ln in lines if "./start.sh" in ln]
            assert starts == [w.format(v=v) for w in want], (cells, v)


def test_cells_order_and_positioning_leg():
    for cells, order in CELL_ORDER.items():
        _, lines = _dry(CELLS=cells)
        legs = _legs(lines)
        assert [int(g[0]) for g in legs] == list(range(len(legs)))
        assert legs[0][1:] == ("-", order[0].split("_")[1], RPP, "start", "P-1", "O_OUT")
        seen = []
        for g in legs:
            if g[1] != "-" and (not seen or seen[-1] != g[1]):
                seen.append(g[1])
        assert seen == order, cells
        for g in legs:
            if g[1] != "-":
                assert g[2] == g[1].split("_")[1]  # 계획기 칸
        n = len(order) * 12 + len(order) // 2 + (1 if cells == "all" else 0)
        assert len(legs) == n
        assert sum("ros2 action send_goal /pode2/navigate_to_pose" in ln for ln in lines) == n


def test_all_parks_at_p1_then_restarts_lattice():
    _, lines = _dry(CELLS="all")
    legs = _legs(lines)
    park = [g for g in legs if g[4] == "park"]
    assert park == [("25", "-", "navfn", RPP, "park", "O_OUT", "P-1")]
    starts = [g for g in legs if g[4] == "start"]
    assert [g[2] for g in starts] == ["navfn", "lattice"]
    i_park = next(i for i, ln in enumerate(lines) if LEG.match(ln) and LEG.match(ln).group(5) == "park")
    sel = max(i for i in range(i_park) if lines[i].startswith("고름: "))
    assert lines[sel] == f"고름: {RPP}"
    park_goal = _at(lines, "send_goal", i_park)
    assert "position: {x: 0.12, y: 0.1}, orientation: {z: 0.707107, w: 0.707107}" in lines[park_goal] \
        or "position: {x: 0.12, y: 0.10}, orientation: {z: 0.707107, w: 0.707107}" in lines[park_goal]
    pause = _at(lines, "{command: 1}", i_park)
    stop = _at(lines, "[robot] ./stop.sh", i_park)
    query = _at(lines, "[robot] ls -t logs/launch_*.log", stop)
    query2 = _at(lines, "[robot] ls -t logs/launch_*.log", query + 1)
    lat = _at(lines, "PLANNER=lattice", i_park)
    idle = _at(lines, "ros2 topic echo /pode2/state --once", lat)
    assert pause < stop < query < query2 < lat < idle < _at(lines, "구간 26 칸 - lattice")
    # bag · CPU 기록은 이어 간다(바꾸는 동안 끄지 않는다)
    assert not [ln for ln in lines[i_park:lat] if "bag_record.sh" in ln or "cpu_" in ln]


def test_each_cell_selects_and_drives_in_order():
    for cells in ("navfn", "all"):
        _, lines = _dry(CELLS=cells)
        marks = [ln for ln in lines if ln.startswith("고름: ") or LEG.match(ln)]
        for cell in CELL_ORDER[cells]:
            c = RPP if cell.startswith("rpp") else BLK["f"]
            idx = [i for i, m in enumerate(marks) if LEG.match(m) and LEG.match(m).group(2) == cell]
            body = marks[idx[0] - 1: idx[-1] + 1]
            assert len(body) == 3 * 7, cell
            for b in range(3):
                sel1, l1, l2, sel2, l3, sel3, l4 = body[7 * b: 7 * b + 7]
                assert sel1 == f"고름: {c}" and sel2 == f"고름: {RPP}" and sel3 == f"고름: {c}"
                got = [LEG.match(x).groups()[3:] for x in (l1, l2, l3, l4)]
                assert got == [(c, "trip", "O_OUT", "E-3"), (c, "cart", "E-3", "Q2"),
                               (RPP, "return", "Q2", "E-3"), (c, "trip", "E-3", "O_OUT")]
        # 자리 잡기 앞에도 RPP를 고른다
        first = next(i for i, m in enumerate(marks) if LEG.match(m))
        assert marks[first - 1] == f"고름: {RPP}"


def test_counted_legs_per_cell_and_returns_are_rpp():
    _, lines = _dry(CELLS="all")
    legs = _legs(lines)
    for cell in CELL_ORDER["all"]:
        c = RPP if cell.startswith("rpp") else BLK["f"]
        mine = [g for g in legs if g[1] == cell]
        assert sum(1 for g in mine if g[3] == c and g[4] == "trip") == 6
        assert sum(1 for g in mine if g[3] == c and g[4] == "cart") == 3
        rets = [g for g in mine if g[4] == "return"]
        assert len(rets) == 3 and all(g[3] == RPP for g in rets)
    assert all(g[3] == RPP for g in legs if g[1] == "-")


def test_compute_ms_watch_uses_block_name():
    for v in ("f", "e"):
        _, lines = _dry(MPPI_A3=v)
        watches = {ln for ln in lines if "지켜봄" in ln}
        assert watches == {f"[pc] 지켜봄: ros2 topic echo --once /pode2/{BLK[v]}/compute_ms std_msgs/msg/Float32"}


def test_goal_poses():
    _, lines = _dry()
    sends = [ln for ln in lines if "send_goal" in ln]
    # E-3 90°, Q2 0°
    assert "position: {x: 0.64, y: 0.24}, orientation: {z: 0.707107, w: 0.707107}" in sends[1]
    assert "position: {x: 1.66, y: 0.15}, orientation: {z: 0.0, w: 1.0}" in sends[2]
    assert "position: {x: 0.18, y: 0.62}" in sends[0]


def _param_lines(lines, cell):
    head = lines.index(f"== {cell} 변수 확인")
    first_leg = next(i for i, ln in enumerate(lines) if LEG.match(ln) and LEG.match(ln).group(2) == cell)
    params = [ln for ln in lines[head:first_leg] if ln.startswith("[pc] ros2 param get ")]
    return head, first_leg, params


def test_params_checked_before_each_cell_with_cell_values():
    for v in ("f", "e", "g"):
        _, lines = _dry(CELLS="all", MPPI_A3=v)
        b = BLK[v]
        common = [
            f"[pc] ros2 param get /pode2/controller_server controller_plugins (in {b} {RPP})",
            f"[pc] ros2 param get /pode2/controller_server {b}.angular_disengage_threshold (num 0.2)",
            f"[pc] ros2 param get /pode2/controller_server {b}.max_angular_accel (num {ACC[v]})",
            f"[pc] ros2 param get /pode2/controller_server {b}.angular_dist_threshold (num {SHIM[v]})",
            f"[pc] ros2 param get /pode2/bt_navigator default_nav_to_pose_bt_xml (tree {b})",
        ]
        navfn = common + [
            "[pc] ros2 param get /pode2/planner_server GridBased.plugin (str nav2_navfn_planner::NavfnPlanner)",
            "[pc] ros2 param get /pode2/global_costmap/global_costmap footprint_padding (num 0.01)",
            "[pc] ros2 param get /pode2/global_costmap/global_costmap footprint (rec -)",
        ]
        lattice = common + [
            "[pc] ros2 param get /pode2/planner_server GridBased.plugin (str nav2_smac_planner::SmacPlannerLattice)",
            "[pc] ros2 param get /pode2/planner_server GridBased.lattice_filepath "
            "(end params/lattice/diff_r005_res0025.json)",
            "[pc] ros2 param get /pode2/planner_server GridBased.analytic_expansion_max_length (num 0.0)",
            "[pc] ros2 param get /pode2/global_costmap/global_costmap footprint_padding (num 0.01)",
            "[pc] ros2 param get /pode2/local_costmap/local_costmap footprint (rec -)",
            "[pc] ros2 param get /pode2/global_costmap/global_costmap footprint "
            "(same /pode2/local_costmap/local_costmap footprint)",
        ]
        prev_end = 0
        for cell in CELL_ORDER["all"]:
            head, first_leg, params = _param_lines(lines, cell)
            assert params == (lattice if cell.endswith("lattice") else navfn), (v, cell)
            # 이전 칸이 끝난 뒤, 이 칸의 첫 다리 전
            assert prev_end < head < first_leg
            prev_end = max(i for i, ln in enumerate(lines) if LEG.match(ln) and LEG.match(ln).group(2) == cell)


def test_temperature_read_before_each_cell_while_stopped():
    for cells in ("navfn", "all"):
        _, lines = _dry(CELLS=cells)
        reads = [i for i, ln in enumerate(lines) if ln == TEMP_CELL]
        assert len(reads) == len(CELL_ORDER[cells])
        for i, cell in zip(reads, CELL_ORDER[cells]):
            head, _, _ = _param_lines(lines, cell)
            # 읽은 줄 다음이 그 칸의 온도 줄, 그 사이에 goal 없음
            assert lines[i + 1].startswith(f"{cell} 앞 온도 ")
            assert i < head and not [ln for ln in lines[i:head] if "send_goal" in ln]


def test_order_temp_bag_cpu_start_drive_cleanup():
    _, lines = _dry()
    temp = _at(lines, "vcgencmd measure_temp")
    bag = _at(lines, "[robot] BAG_MPPI_A3=f BAG_IMU=1 ./bag_record.sh start pode2 1210_navfn_a3f")
    cpu = _at(lines, "cpu_log.py --out logs/cpu_1210_navfn_a3f.csv --interval 1 --match component_container --match pode_fsm")
    before = _at(lines, "[robot] ls -t logs/launch_*.log")
    start = _at(lines, NAVFN_START.format(v="f"))
    tree = _at(lines, "default_nav_to_pose_bt_xml (tree FollowPathMPPI_G_settle_A3_e_f)")
    first = _at(lines, "ros2 action send_goal")
    back = max(i for i, ln in enumerate(lines) if "{data: FollowPathGoal}" in ln)
    pause = _at(lines, "{command: 1}")
    stop = _at(lines, "[robot] ./stop.sh")
    cpu_stop = _at(lines, "logs/cpu_1210_navfn_a3f.pid ] || exit 0")
    bag_stop = _at(lines, "[robot] ./bag_record.sh stop")
    after = _at(lines, "[robot] ls -t logs/launch_*.log", bag_stop)
    fetch = _at(lines, "nav2fleet_real/bags/1210_navfn_a3f")
    logs = _at(lines, "nav2fleet_real/logs/cpu_1210_navfn_a3f.*")
    launch = _at(lines, "nav2fleet_real/logs/launch_")
    report = _at(lines, f"timing_report.py --bag")
    assert temp < bag < cpu < before < start < tree < first < back < pause < stop < cpu_stop < bag_stop \
        < after < fetch <= logs < launch < report
    assert f"--controller {BLK['f']}" in lines[report]


def test_cleanup_fetches_each_launch_log_with_its_own_scp():
    _, lines = _dry(CELLS="all")
    scps = [ln for ln in lines if "scp" in ln and "nav2fleet_real/logs/launch_" in ln]
    assert len(scps) == 2
    assert "logs/launch_navfn.log" in scps[0] and "logs/launch_lattice.log" in scps[1]


def test_blocks_option_shortens_and_tag_is_used():
    _, lines = _dry(BLOCKS="2", TAG="1210_x", RVIZ="0")
    legs = _legs(lines)
    assert len(legs) == 1 + 2 * 2 * 4
    assert sum(1 for g in legs if g[1] == "mppi_navfn" and g[4] == "cart") == 2
    assert not [ln for ln in lines if "rviz_pc.sh" in ln]
    assert any("bag_record.sh start pode2 1210_x" in ln for ln in lines)


def test_rviz_starts_once():
    _, lines = _dry(CELLS="all")
    assert sum("rviz_pc.sh" in ln for ln in lines) == 1


def test_bad_values_are_refused():
    for extra in ({"DRY": "yes"}, {"RVIZ": "2"}, {"TAG": "a b"}, {"BLOCKS": "0"}, {"BLOCKS": "4"},
                  {"DRY_TEMP": "hot"}, {"TEMP_POLL_S": "x"}, {"DRY": "0", "PC_SIM": "1", "CELLS": "all",
                                                             "OUT_DIR": "/nonexistent"}):
        run, _ = _dry(**extra)
        assert run.returncode == 2, extra


def test_hot_robot_dry_exits_2_and_starts_nothing():
    run, lines = _dry(DRY_TEMP="70.1")
    assert run.returncode == 2, run.stdout + run.stderr
    assert [ln for ln in lines if ln.startswith(("[robot] ", "[pc] "))] == ["[robot] vcgencmd measure_temp"]
    run, _ = _dry(DRY_TEMP="70.0")
    assert run.returncode == 0


def test_hot_robot_real_mode_with_fake_ssh_exits_2_and_starts_nothing(tmp_path):
    fake = tmp_path / "bin"
    fake.mkdir()
    for tool in ("ssh", "scp", "ros2", "ss"):
        (fake / tool).write_text(
            f'#!/bin/bash\necho "{tool} $*" >> "{tmp_path}/calls.log"\n'
            'case "$*" in *measure_temp*) echo "temp=72.5\'C" ;; esac\nexit 0\n')
        (fake / tool).chmod(0o755)
    env = {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path), "OUT_DIR": str(tmp_path / "runs"),
           "TAG": "hot_test", "MPPI_A3": "f", "ROBOT_HOST": "pinky@fake.invalid",
           "FETCH_DIR": str(tmp_path / "robot")}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    assert run.returncode == 2, run.stdout + run.stderr
    assert "72.5" in run.stdout
    calls = (tmp_path / "calls.log").read_text().splitlines()
    remote = [c for c in calls if c.startswith("ssh ") and " -fN " not in c and " -O exit " not in c]
    assert len(remote) == 1 and "vcgencmd measure_temp" in remote[0]
    assert not [c for c in calls if re.search(r"start\.sh|bag_record|cpu_log|^ros2 |^scp ", c)]
    # ControlMaster 연결 하나를 열고 닫는다
    assert sum(" -fN " in c and "ControlMaster=yes" in c for c in calls) == 1
    assert sum(" -O exit " in c for c in calls) == 1
    assert "ControlPath=" in remote[0]


def test_param_read_failure_stops():
    src = SCRIPT.read_text()
    assert re.search(r'raw=\$\(timeout 15 ros2 param get "\$node" "\$name" 2>&1\) \\\n'
                     r'.*\n\s+\|\| \{ prow .* 0; die ', src)
    assert '[ "$ok" != 0 ] || die' in src


def test_started_only_after_bag_start():
    src = SCRIPT.read_text()
    bag = src.index('./bag_record.sh start $NS $TAG" || die')
    assert src.index("\nstarted=1\n") > bag


def _body(src, name):
    i = src.index(f"\n{name}() {{")
    return src[i:src.index("\n}\n", i)]


def test_no_robot_ssh_inside_a_cell_source():
    src = SCRIPT.read_text()
    for name in ("drive_cell", "leg", "select_ctl"):
        assert "rs " not in _body(src, name) and "ssh" not in _body(src, name), name


def test_robot_ssh_gives_up_on_a_dead_connection():
    src = SCRIPT.read_text()
    line = next(ln for ln in src.splitlines() if ln.startswith("SSH_OPTS=("))
    for opt in ("BatchMode=yes", "ConnectTimeout=5", "ServerAliveInterval=5", "ServerAliveCountMax=3"):
        assert opt in line


def test_watchers_stay_in_run_group():
    src = SCRIPT.read_text()
    assert re.search(r"timeout --foreground -s INT .+? ros2 topic echo --once", src)
    assert 'stop_watches "${pids[@]}"' in src


def test_idle_mark_is_written_as_soon_as_idle_is_seen():
    # IDLE을 본 판은 같은 조회의 실패 줄이나 그 뒤 변수 확인 실패로 멈춰도 IDLE=0이다
    src = _body(SCRIPT.read_text(), "launch")
    mark = src.index('[ "$st" = IDLE ] && echo "$RUN_ID $(date +%T)" > "$(mark idle "$L")"')
    fail = src.index('rs \'grep -q -E "Failed to load|process has died"')
    ok = src.index('[ "$st" = IDLE ] && { ok=1; break; }')
    assert mark < fail < ok
    assert SCRIPT.read_text().count('> "$(mark idle') == 1


def test_launch_mark_names_only_a_new_launch_log_of_this_run():
    src = SCRIPT.read_text()
    body = _body(src, "launch")
    before = body.index('newest_launch "logs/launch_before_$L.log" || die')
    launched = body.index('launched_L+=("$L")')
    start = body.index("./start.sh $NS")
    assert before < launched < start
    assert "newest=$(rs 'ls -t logs/launch_*.log 2> /dev/null | head -1')" in _body(src, "newest_launch")
    fetch = _body(src, "fetch_launch")
    assert '[ "$name" = "${launch_before[$L]:-}" ]' in fetch
    # 가져오기가 끝까지 성공한 로그만(중간에 끊긴 scp는 덜 받은 파일을 남긴다)
    assert 'scp -q "${SSH_OPTS[@]}" "$R:nav2fleet_real/$name" "$out/" && fetched=1' in fetch
    assert '[ "$fresh" = 1 ] && [ "$fetched" = 1 ]' in fetch
    # 가져오기 전에 같은 이름의 PC 파일이 없어야 이 판에서 가져온 로그다
    assert fetch.index('[ -e "$dst" ] || fresh=1') < fetch.index("scp")
    assert fetch.index("scp") < fetch.index('> "$(mark launch "$L")"')
    assert 'echo "$RUN_ID $dst"' in fetch
    # 계획기를 바꿀 때는 stop.sh 뒤에 이름을 적는다
    end = _body(src, "end_launch")
    assert end.index("./stop.sh") < end.index('newest_launch "logs/launch_$L.log" || die')


def test_marks_carry_the_run_id_and_bad_ids_are_refused():
    run, lines = _dry(RUN_ID="r1")
    assert run.returncode == 0 and any("실행 번호 r1" in ln for ln in lines)
    for bad in ("a b", "x;y", ""):
        run, _ = _dry(RUN_ID=bad)
        assert run.returncode == 2, bad


def test_dry_run_leaves_no_marks():
    # 실물 판이 남긴 표식은 그대로 두고, DRY가 새 표식을 만들지 않는지만 본다
    runs = HERE.parent / "runs"
    before = sorted(runs.glob("idle_*")) if runs.exists() else []
    _, lines = _dry(CELLS="all")
    assert not any("idle_" in ln for ln in lines)
    assert (sorted(runs.glob("idle_*")) if runs.exists() else []) == before


# ---- 가짜 로봇(ssh · scp · ros2 · ss · sleep)으로 실제 흐름 ----
FAKE_SSH = r'''#!/bin/bash
S=@S@
echo "ssh $*" >> $S/calls.log
case "$*" in *" -fN "*|*" -O exit "*) exit 0 ;; esac
cmd="${@: -1}"
case "$cmd" in
  *start.sh*) n=$(cat $S/starts 2> /dev/null || echo 0); echo $((n + 1)) > $S/starts
    case "$cmd" in *PLANNER=lattice*) echo lattice > $S/planner ;; *) echo navfn > $S/planner ;; esac ;;
  *"Failed to load"*) exit 1 ;;
  *launch.pid*) exit 1 ;;
  *"ls -t logs/launch_"*) echo "logs/launch_$(cat $S/starts 2> /dev/null || echo 0).log" ;;
  *measure_temp*) i=$(cat $S/tn 2> /dev/null || echo 0); echo $((i + 1)) > $S/tn
    read -r -a T <<< "${FAKE_TEMPS:-50.0}"; k=$i; [ $k -lt ${#T[@]} ] || k=$((${#T[@]} - 1))
    echo "temp=${T[$k]}'C"; echo "throttled=0x0" ;;
  *SOURCE_COMMIT*) echo abc ;;
  *default_controller=*) bash -c "${cmd#*; }"; rc=$?; exit ${FAKE_TREE_RC:-$rc} ;;
esac
exit 0
'''
FAKE_SCP = r'''#!/bin/bash
S=@S@
echo "scp $*" >> $S/calls.log
dst="${@: -1}"
for a in "$@"; do case "$a" in *:nav2fleet_real/logs/launch_*) echo x > "$dst/$(basename "$a")" ;; esac; done
exit ${FAKE_SCP_RC:-0}
'''
FAKE_ROS2 = r'''#!/bin/bash
S=@S@
echo "ros2 $*" >> $S/calls.log
case "$*" in
  *controller_selector*) d="${@: -1}"; d=${d#\{data: }; echo "${d%\}}" > $S/sel ;;
  *compute_ms*) b=$(sed -n 's#.*/pode2/\([^/]*\)/compute_ms.*#\1#p' <<< "$*")
    [ "$(cat $S/sel 2> /dev/null)" = "$b" ] && echo "data: 1.0" ;;
  *"/pode2/state"*) echo IDLE ;;
  *battery*) echo 90.0 ;;
  *_action/status*) echo "status_list:"
    for id in $(cat $S/robot_ids 2> /dev/null); do
      printf -- "- goal_info:\n    goal_id:\n      uuid:\n      - %d\n  status: 4\n" $((16#$id)); done
    [ -n "${FAKE_ACTIVE:-}" ] && printf -- "- goal_info:\n    goal_id:\n      uuid:\n      - 250\n  status: 2\n"
    echo "---" ;;
  *send_goal*) n=$(cat $S/sent 2> /dev/null || echo 0); echo $((n + 1)) > $S/sent; id=$(printf '%02x' $((n + 1)))
    if [ "$n" -lt "${FAKE_NOACCEPT:-0}" ] || [ "$n" = "${FAKE_NOACCEPT_AT:-x}" ]; then
      [ -n "${FAKE_LOST:-}" ] && echo $id >> $S/robot_ids  # 로봇은 받아 실행했지만 응답이 오지 않음
      echo "Waiting for an action server to become available..."; echo "Sending goal:"; exit 124; fi
    echo $id >> $S/robot_ids
    echo "Goal accepted with ID: $id"; echo "Goal finished with status: ${FAKE_STATUS:-SUCCEEDED}" ;;
  "param get "*)
    case "$4" in
      controller_plugins) echo "String values are: ['FollowPathGoal', 'FollowPathMPPI_G_settle_A3_e', 'FollowPathMPPI_G_settle_A3_e_f']" ;;
      *.angular_disengage_threshold) echo "Double value is: 0.2" ;;
      *.max_angular_accel) echo "Double value is: ${FAKE_ACC:-3.2}" ;;
      *.angular_dist_threshold) echo "Double value is: 0.25" ;;
      default_nav_to_pose_bt_xml) echo "String value is: $FAKE_TREE_PATH" ;;
      GridBased.plugin) if [ "$(cat $S/planner)" = lattice ]; then echo "String value is: nav2_smac_planner::SmacPlannerLattice"
        else echo "String value is: nav2_navfn_planner::NavfnPlanner"; fi ;;
      GridBased.lattice_filepath) echo "String value is: /home/p/nav2fleet_ws/params/lattice/diff_r005_res0025.json" ;;
      GridBased.analytic_expansion_max_length) echo "Double value is: 0.0" ;;
      footprint_padding) echo "Double value is: 0.01" ;;
      footprint) echo "String value is: [[0.07, 0.05], [-0.07, 0.05]]" ;;
      *) exit 1 ;;
    esac ;;
esac
exit 0
'''
FAKE_SS = '#!/bin/bash\necho "UNCONN 0 0 0.0.0.0:11811 0.0.0.0:*"\n'
FAKE_SLEEP = '#!/bin/bash\necho "sleep $*" >> @S@/calls.log\nexit 0\n'


BT_KEEP = HERE.parents[3] / "pode/pode_nav_config/bt/navigate_to_pose_w_replanning_and_recovery_goal_keep.xml"


def _tree(path, ctl, extra=""):
    """키트가 만드는 행동 트리 사본: 길 유지 트리에서 기본 FollowPathGoal만 ctl로(tree_with_goal_controller와 같다)"""
    text = BT_KEEP.read_text()
    assert text.count('default_controller="FollowPathGoal"') == 1
    path.write_text(text.replace('default_controller="FollowPathGoal"', f'default_controller="{ctl}"') + extra)
    return str(path)


def _fake_robot(tmp_path, tag="dup"):
    fake = tmp_path / "bin"
    fake.mkdir()
    for tool, text in (("ssh", FAKE_SSH), ("scp", FAKE_SCP), ("ros2", FAKE_ROS2), ("ss", FAKE_SS),
                       ("sleep", FAKE_SLEEP)):
        (fake / tool).write_text(text.replace("@S@", str(tmp_path)))
        (fake / tool).chmod(0o755)
    (tmp_path / "ros_setup.bash").write_text("")
    return {"PATH": f"{fake}:/usr/bin:/bin", "HOME": str(tmp_path), "OUT_DIR": str(tmp_path / "runs"),
            "FETCH_DIR": str(tmp_path / "robot"), "TAG": tag, "MPPI_A3": "f", "RVIZ": "0",
            "ROBOT_HOST": "pinky@fake.invalid", "ROS_SETUP": str(tmp_path / "ros_setup.bash"),
            "NAV2FLEET_WS_SETUP": str(tmp_path / "none.bash"), "DISCOVERY_SERVER": "off", "RUN_ID": "r9",
            "FAKE_TREE_PATH": _tree(tmp_path / "nav2_tree_mppi_a3f_123.xml", "FollowPathMPPI_G_settle_A3_e_f")}


def _run(tmp_path, **extra):
    env = {**_fake_robot(tmp_path), **extra}
    run = subprocess.run(["bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=120)
    calls = (tmp_path / "calls.log").read_text().splitlines() if (tmp_path / "calls.log").exists() else []
    return run, calls


def _remote(c):
    return c.startswith("ssh ") and " -fN " not in c and " -O exit " not in c


def _goals_before(calls):
    """원격 ssh마다 그 앞에 보낸 goal 수"""
    n, out = 0, []
    for c in calls:
        if c.startswith("ros2 action send_goal"):
            n += 1
        elif _remote(c):
            out.append((n, c))
    return out


def test_old_marks_refuse_a_rerun_with_the_same_tag(tmp_path):
    for name in ("idle_dup_navfn.txt", "idle_dup_lattice.txt", "launch_dup_navfn.txt",
                 "launch_dup_lattice.txt", "legs_dup.csv", "params_dup.csv"):
        case = tmp_path / name.split(".")[0]
        case.mkdir()
        (case / "runs").mkdir()
        (case / "runs" / name).write_text("old\n")
        run, calls = _run(case)
        assert run.returncode == 1, run.stdout + run.stderr
        assert "이미 있다" in run.stdout and name in run.stdout
        assert not calls


def test_real_all_cells_with_fake_robot(tmp_path):
    run, calls = _run(tmp_path, CELLS="all", BLOCKS="1")
    assert run.returncode == 0, run.stdout + run.stderr
    goals = [c for c in calls if c.startswith("ros2 action send_goal")]
    assert len(goals) == 1 + 8 + 1 + 1 + 8
    # 칸 안(첫 goal부터 마지막 goal까지)에는 로봇 ssh가 없다. 칸 사이 · 계획기 바꿈 · 시작 · 정리에만
    assert {n for n, _ in _goals_before(calls)} <= {0, 5, 10, 15, 19}
    # 칸 사이 온도 읽기
    temps = [n for n, c in _goals_before(calls) if "measure_temp; vcgencmd get_throttled" in c]
    assert temps == [0, 5, 10, 15]
    # 계획기마다 한 번: 지난 로그 이름 → start.sh, 바꿀 때 stop.sh 뒤 이름
    remote = [c for c in calls if _remote(c)]
    starts = [i for i, c in enumerate(remote) if "./start.sh" in c]
    assert len(starts) == 2 and "PLANNER=lattice" in remote[starts[1]] and "PLANNER" not in remote[starts[0]]
    assert "ls -t logs/launch_" in remote[starts[0] - 1] and "ls -t logs/launch_" in remote[starts[1] - 1]
    stop = next(i for i, c in enumerate(remote) if c.endswith("./stop.sh"))
    assert starts[0] < stop < starts[1]
    assert sum("bag_record.sh start" in c for c in remote) == 1
    assert sum("bag_record.sh stop" in c for c in remote) == 1
    # 표식: 계획기마다 IDLE · launch 로그
    runs = tmp_path / "runs"
    for L, log in (("navfn", "launch_1.log"), ("lattice", "launch_2.log")):
        assert (runs / f"idle_dup_{L}.txt").read_text().startswith("r9 ")
        assert (runs / f"launch_dup_{L}.txt").read_text() == f"r9 {tmp_path / 'robot' / log}\n"
    launch_scps = [c for c in calls if c.startswith("scp ") and "nav2fleet_real/logs/launch_" in c]
    assert len(launch_scps) == 2
    # 다리 CSV
    with open(runs / "legs_dup.csv") as f:
        rows = list(csv.DictReader(f))
    assert list(rows[0].keys()) == ["tag", "idx", "cell", "planner", "ctl", "kind", "from", "to", "cli_s",
                                    "status", "compute_ms"]
    assert len(rows) == 19 and all(r["status"] == "SUCCEEDED" and r["compute_ms"] == "ok" for r in rows)
    assert [r["kind"] for r in rows if r["cell"] == "-"] == ["start", "park", "start"]
    assert [r["cell"] for r in rows if r["cell"] != "-"][::4] == CELL_ORDER["all"]
    # 변수 CSV: 칸마다 읽은 값 모두
    with open(runs / "params_dup.csv") as f:
        prow = list(csv.DictReader(f))
    assert list(prow[0].keys()) == ["run_id", "cell", "node", "param", "value", "ok"]
    per = {c: [r for r in prow if r["cell"] == c] for c in CELL_ORDER["all"]}
    assert [len(per[c]) for c in CELL_ORDER["all"]] == [8, 8, 11, 11]  # shim 문턱 확인 하나 더
    assert all(r["run_id"] == "r9" and r["ok"] in ("1", "rec") for r in prow)
    assert any(r["param"] == "controller_plugins" and "'FollowPathGoal'" in r["value"] for r in prow)
    assert [r["ok"] for r in per["rpp_lattice"] if r["param"] == "footprint"] == ["rec", "1"]


def test_hot_between_cells_waits_instead_of_exiting(tmp_path):
    run, calls = _run(tmp_path, CELLS="navfn", BLOCKS="1", FAKE_TEMPS="50.0 50.0 72.0 65.0", TEMP_POLL_S="7")
    assert run.returncode == 0, run.stdout + run.stderr
    assert "72.0" in run.stdout and "65.0" in run.stdout
    n = 0
    waits = []
    for c in calls:
        if c.startswith("ros2 action send_goal"):
            n += 1
        elif c == "sleep 7":
            waits.append(n)
    assert waits == [5]  # 첫 칸(자리 잡기 + 4다리) 뒤, 둘째 칸 전에 한 번 기다림
    temps = [n for n, c in _goals_before(calls) if "measure_temp; vcgencmd get_throttled" in c]
    assert temps == [0, 5, 5]
    assert len([c for c in calls if c.startswith("ros2 action send_goal")]) == 9


def test_param_mismatch_stops_before_driving_and_cleans_up(tmp_path):
    run, calls = _run(tmp_path, FAKE_ACC="2.0")
    assert run.returncode == 1, run.stdout + run.stderr
    assert not [c for c in calls if "send_goal" in c]
    assert any(c.endswith("./stop.sh") for c in calls if _remote(c))
    assert any("bag_record.sh stop" in c for c in calls)
    with open(tmp_path / "runs" / "params_dup.csv") as f:
        rows = list(csv.DictReader(f))
    assert rows[-1]["param"].endswith(".max_angular_accel") and rows[-1]["value"] == "2.0" \
        and rows[-1]["ok"] == "0"


def _tree_row(tmp_path):
    with open(tmp_path / "runs" / "params_dup.csv") as f:
        return [r for r in csv.DictReader(f) if r["param"] == "default_nav_to_pose_bt_xml"][-1]


def test_wrong_tree_or_variant_stops(tmp_path):
    run, calls = _run(tmp_path, FAKE_TREE_PATH=_tree(tmp_path / "t.xml", "FollowPathMPPI_G_settle_A3_e"))
    assert run.returncode == 1 and "default_nav_to_pose_bt_xml" in run.stdout
    assert not [c for c in calls if "send_goal" in c]
    assert _tree_row(tmp_path)["ok"] == "0"


def test_tree_checked_by_content_on_the_robot_not_by_name(tmp_path):
    # release 키트는 행동 트리 사본 이름이 nav2_tree_goal_이다. 내용(기본 controller)이 맞으면 돈다
    tree = _tree(tmp_path / "nav2_tree_goal_ab12.xml", "FollowPathMPPI_G_settle_A3_e_f")
    run, calls = _run(tmp_path, BLOCKS="1", FAKE_TREE_PATH=tree)
    assert run.returncode == 0, run.stdout + run.stderr
    asks = [c for c in calls if _remote(c) and "default_controller=" in c]
    # 칸 변수 확인마다 한 번, 그 칸 goal 전에
    assert len(asks) == run.stdout.count("변수 확인") >= 1
    assert all(f"""grep -oE 'default_controller="[^"]*"' '{tree}'""" in a for a in asks)
    first_goal = next(i for i, c in enumerate(calls) if c.startswith("ros2 action send_goal"))
    assert calls.index(asks[0]) < first_goal
    row = _tree_row(tmp_path)
    assert row["value"] == tree and row["ok"] == "1"


def test_release_name_with_the_default_tree_stops(tmp_path):
    run, calls = _run(tmp_path, FAKE_TREE_PATH=_tree(tmp_path / "nav2_tree_goal_ab12.xml", "FollowPathGoal"))
    assert run.returncode == 1 and "default_nav_to_pose_bt_xml" in run.stdout
    assert not [c for c in calls if "send_goal" in c]
    assert _tree_row(tmp_path)["ok"] == "0"


def test_a3_name_only_in_a_comment_beside_the_default_tree_stops(tmp_path):
    # 블록 이름이 주석에만 있고 기본값은 FollowPathGoal: 값이 둘이라 멈춘다(줄 수가 아니라 값을 본다)
    tree = _tree(tmp_path / "nav2_tree_goal_ab12.xml", "FollowPathGoal",
                 '<!-- default_controller="FollowPathMPPI_G_settle_A3_e_f" -->\n')
    run, calls = _run(tmp_path, FAKE_TREE_PATH=tree)
    assert run.returncode == 1 and "default_nav_to_pose_bt_xml" in run.stdout
    assert not [c for c in calls if "send_goal" in c]


def test_two_defaults_on_one_line_stop(tmp_path):
    tree = _tree(tmp_path / "nav2_tree_goal_ab12.xml", "FollowPathMPPI_G_settle_A3_e_f",
                 '<x default_controller="FollowPathMPPI_G_settle_A3_e_f" default_controller="FollowPathGoal"/>\n')
    run, calls = _run(tmp_path, FAKE_TREE_PATH=tree)
    assert run.returncode == 1 and not [c for c in calls if "send_goal" in c]


def test_failed_robot_grep_stops_even_with_the_right_output(tmp_path):
    # 맞는 줄을 찍고도 ssh가 실패하면(연결 끊김 255) 멈춘다
    run, calls = _run(tmp_path, FAKE_TREE_RC="255")
    assert run.returncode == 1 and "default_nav_to_pose_bt_xml" in run.stdout
    assert not [c for c in calls if "send_goal" in c]


def test_missing_tree_file_stops(tmp_path):
    run, calls = _run(tmp_path, FAKE_TREE_PATH=str(tmp_path / "gone.xml"))
    assert run.returncode == 1 and not [c for c in calls if "send_goal" in c]


def test_tree_path_with_odd_characters_stops_without_asking_the_robot(tmp_path):
    run, calls = _run(tmp_path, FAKE_TREE_PATH="/tmp/x';reboot;'.xml")
    assert run.returncode == 1 and "default_nav_to_pose_bt_xml" in run.stdout
    assert not [c for c in calls if _remote(c) and "default_controller=" in c]
    assert not [c for c in calls if "send_goal" in c]


def test_failed_leg_stops_the_run(tmp_path):
    run, calls = _run(tmp_path, FAKE_STATUS="ABORTED")
    assert run.returncode == 1
    assert len([c for c in calls if c.startswith("ros2 action send_goal")]) == 1
    assert any(c.endswith("./stop.sh") for c in calls if _remote(c))


def test_no_launch_mark_when_scp_fails(tmp_path):
    run, _ = _run(tmp_path, BLOCKS="1", FAKE_SCP_RC="1")
    assert run.returncode == 0, run.stdout + run.stderr
    assert (tmp_path / "runs" / "idle_dup_navfn.txt").exists()
    assert not (tmp_path / "runs" / "launch_dup_navfn.txt").exists()


def test_no_launch_mark_when_local_log_already_there(tmp_path):
    (tmp_path / "robot").mkdir()
    (tmp_path / "robot" / "launch_1.log").write_text("old\n")
    run, _ = _run(tmp_path, BLOCKS="1")
    assert run.returncode == 0, run.stdout + run.stderr
    assert not (tmp_path / "runs" / "launch_dup_navfn.txt").exists()
    # 이미 있던 PC 파일은 덮어쓰지 않는다(가져오기를 건너뛴다)
    assert (tmp_path / "robot" / "launch_1.log").read_text() == "old\n"


# ---- 칸 하나만: 시뮬 조건을 채운 칸만 돌 수 있게(예: 라티스 4차만 통과하면 rpp_lattice) ----
def test_single_cell_runs_only_that_cell_on_its_planner():
    for cell, planner in (("rpp_navfn", "navfn"), ("mppi_navfn", "navfn"),
                          ("rpp_lattice", "lattice"), ("mppi_lattice", "lattice")):
        run, lines = _dry(CELLS=cell)
        assert run.returncode == 0, run.stdout + run.stderr
        cells = {m.group(1) for m in map(re.compile(r"^구간 \d+ 칸 (\S+) ").match, lines) if m} - {"-"}
        assert cells == {cell}, (cell, cells)
        starts = [ln for ln in lines if "./start.sh" in ln]
        assert len(starts) == 1 and ("PLANNER=lattice" in starts[0]) is (planner == "lattice")
        assert any(f"== {cell} 변수 확인" in ln for ln in lines)
        assert any(f"1210_{cell}_a3f" in ln for ln in lines)


# ---- 카트 신호(WAIT_GO=1): 띄운 뒤 신호 파일이 생길 때까지 goal을 보내지 않는다 ----
def test_wait_go_waits_after_launch_and_before_the_first_goal():
    _, lines = _dry(CELLS="mppi_navfn", WAIT_GO="1")
    start = _at(lines, "./start.sh")
    wait = _at(lines, "[pc] 기다림: 카트 신호")
    goal = _at(lines, "ros2 action send_goal")
    assert start < wait < goal
    assert wait < _at(lines, "== mppi_navfn 변수 확인")
    _, lines = _dry(CELLS="mppi_navfn")
    assert not [ln for ln in lines if "카트 신호" in ln]


def test_bad_wait_go_or_bag_costmap_exits_2():
    for name in ("WAIT_GO", "BAG_COSTMAP"):
        for v in ("", "2", "yes", " 1"):
            run, _ = _dry(**{name: v})
            assert run.returncode == 2 and f"bad {name}" in run.stdout, (name, v)


def test_bag_costmap_adds_the_switch_to_the_bag_start_only_when_on():
    _, lines = _dry(CELLS="mppi_navfn", BAG_COSTMAP="1")
    assert "[robot] BAG_COSTMAP=1 BAG_MPPI_A3=f BAG_IMU=1 ./bag_record.sh start pode2 1210_mppi_navfn_a3f" in lines
    _, lines = _dry(CELLS="mppi_navfn")
    assert "[robot] BAG_MPPI_A3=f BAG_IMU=1 ./bag_record.sh start pode2 1210_mppi_navfn_a3f" in lines


def test_real_wait_go_sends_no_goal_until_the_signal_file(tmp_path):
    env = {**_fake_robot(tmp_path), "CELLS": "mppi_navfn", "BLOCKS": "1", "WAIT_GO": "1"}
    proc = subprocess.Popen(["bash", str(SCRIPT)], env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
    idle = tmp_path / "runs" / "idle_dup_navfn.txt"
    end = time.monotonic() + 60
    while not idle.exists() and time.monotonic() < end and proc.poll() is None:
        time.sleep(0.05)
    assert idle.exists()
    time.sleep(0.5)
    calls = (tmp_path / "calls.log").read_text().splitlines()
    assert not [c for c in calls if c.startswith("ros2 action send_goal")]
    (tmp_path / "runs" / "go_dup").write_text("카트 놓음\n")
    out, _ = proc.communicate(timeout=120)
    assert proc.returncode == 0, out
    calls = (tmp_path / "calls.log").read_text().splitlines()
    assert len([c for c in calls if c.startswith("ros2 action send_goal")]) == 1 + 4
    assert "카트 신호 받음" in out


def test_old_cart_signal_refuses_only_when_waiting(tmp_path):
    for wait, rc in (("1", 1), ("0", 0)):
        case = tmp_path / f"w{wait}"
        case.mkdir()
        (case / "runs").mkdir()
        (case / "runs" / "go_dup").write_text("old\n")
        run, calls = _run(case, WAIT_GO=wait, CELLS="mppi_navfn", BLOCKS="1")
        assert run.returncode == rc, run.stdout + run.stderr
        if rc:
            assert "이미 있다" in run.stdout and "go_dup" in run.stdout and not calls


# ---- goal 응답이 없으면 다시 보내지 않고 멈춘다(재전송은 12-10 사용자 결정으로 뺌) ----
def _sent(calls):
    return [c for c in calls if c.startswith("ros2 action send_goal")]


def test_unaccepted_goal_is_not_resent(tmp_path):
    run, calls = _run(tmp_path, CELLS="mppi_navfn", BLOCKS="1", FAKE_NOACCEPT="1")
    assert run.returncode == 1
    assert len(_sent(calls)) == 1 and "NO_RESULT" in run.stdout
    assert not any("_action/status" in c for c in calls)
    assert not (tmp_path / "runs" / "resent_dup.txt").exists()


# ---- ORDER=abba: 한 launch 안에서 묶음마다 MPPI · RPP 순서를 바꾼다(MPPI 먼저) ----
def _block_cells(tmp_path):
    with open(tmp_path / "runs" / "legs_dup.csv") as f:
        rows = [r for r in csv.DictReader(f) if r["kind"] != "start"]
    assert len(rows) % 4 == 0
    return [rows[i]["cell"] for i in range(0, len(rows), 4)]


def test_abba_alternates_blocks_and_checks_each_cell_once(tmp_path):
    run, _ = _run(tmp_path, CELLS="navfn", BLOCKS="3", ORDER="abba")
    assert run.returncode == 0, run.stdout + run.stderr
    assert _block_cells(tmp_path) == ["mppi_navfn", "rpp_navfn", "rpp_navfn", "mppi_navfn", "mppi_navfn", "rpp_navfn"]
    assert run.stdout.count("== mppi_navfn 변수 확인") == 1 and run.stdout.count("== rpp_navfn 변수 확인") == 1


def test_seq_order_stays_as_before(tmp_path):
    run, _ = _run(tmp_path, CELLS="navfn", BLOCKS="2")
    assert run.returncode == 0, run.stdout + run.stderr
    assert _block_cells(tmp_path) == ["rpp_navfn", "rpp_navfn", "mppi_navfn", "mppi_navfn"]


def test_bad_order_exits_2():
    r = subprocess.run(["bash", str(SCRIPT)], env={**os.environ, "DRY": "1", "MPPI_A3": "f", "ORDER": "zz"},
                       capture_output=True, text=True, timeout=60)
    assert r.returncode == 2 and "bad ORDER" in r.stdout


# ---- TEMP_MAX(사용자 결정 12-10 20시: 78 °C까지 올림, 80 °C 넘게는 안 됨) ----
def test_temp_max_can_be_raised_to_78():
    run, _ = _dry(DRY_TEMP="75.0", TEMP_MAX="78")
    assert run.returncode == 0, run.stdout + run.stderr
    run, _ = _dry(DRY_TEMP="78.1", TEMP_MAX="78")
    assert run.returncode == 2
    run, _ = _dry(DRY_TEMP="70.1")
    assert run.returncode == 2  # 기본은 70 °C 그대로


def test_bad_temp_max_is_refused():
    for v in ("x", "80.5", "90", ""):
        run, _ = _dry(TEMP_MAX=v)
        assert run.returncode == 2 and "bad TEMP_MAX" in run.stdout, v


# ---- START=O_OUT: 앞 판이 O_OUT에서 끝났으면 그 자리에서 띄우고 자리 잡기 구간을 뺀다(사용자 12-10 20시) ----
def test_start_at_o_out_launches_there_and_skips_the_start_leg():
    run, lines = _dry(START="O_OUT", CELLS="mppi_navfn", BLOCKS="1")
    assert run.returncode == 0, run.stdout + run.stderr
    starts = [ln for ln in lines if "./start.sh" in ln]
    assert starts and all(" 0.18 0.62 2.4511 " in ln for ln in starts), starts
    assert not any("start P-1 -> O_OUT" in ln for ln in lines)


def test_default_start_stays_p1_and_bad_start_is_refused():
    run, lines = _dry(CELLS="mppi_navfn", BLOCKS="1")
    assert any(" 0.12 0.10 1.5708 " in ln for ln in lines if "./start.sh" in ln)
    run, _ = _dry(START="Q2")
    assert run.returncode == 2 and "bad START" in run.stdout


# ---- MPPI_A3=g: A3g 블록 이름 · shim 문턱 0.5 확인(사용자 결정 12-10 저녁) ----
def test_a3g_drives_its_own_block_and_checks_the_050_shim_threshold():
    run, lines = _dry(MPPI_A3="g", CELLS="mppi_navfn", BLOCKS="1")
    assert run.returncode == 0, run.stdout + run.stderr
    text = "\n".join(lines)
    assert "FollowPathMPPI_G_settle_A3_e_f_g" in text and "MPPI_A3=g ./start.sh" in text
    assert "FollowPathMPPI_G_settle_A3_e_f_g.angular_dist_threshold" in text
    assert "BAG_MPPI_A3=g" in text


def test_a3f_checks_the_025_shim_threshold():
    run, lines = _dry(MPPI_A3="f", CELLS="mppi_navfn", BLOCKS="1")
    assert run.returncode == 0
    assert "FollowPathMPPI_G_settle_A3_e_f.angular_dist_threshold" in "\n".join(lines)


# ---- RETURN=same: 돌아오는 구간도 칸 controller로(12-10 21시 사용자: 마지막 바퀴는 MPPI만) ----
def _return_legs(lines):
    return [ln for ln in lines if " return Q2 -> E-3" in ln and LEG.match(ln)]


def test_return_same_drives_the_return_leg_with_the_cell_controller():
    run, lines = _dry(MPPI_A3="g", CELLS="mppi_navfn", BLOCKS="1", RETURN="same")
    assert run.returncode == 0, run.stdout + run.stderr
    legs = _return_legs(lines)
    assert len(legs) == 1 and "FollowPathMPPI_G_settle_A3_e_f_g" in legs[0], legs


def test_return_default_stays_rpp_and_bad_return_is_refused():
    run, lines = _dry(MPPI_A3="g", CELLS="mppi_navfn", BLOCKS="1")
    assert run.returncode == 0
    legs = _return_legs(lines)
    assert len(legs) == 1 and f" {RPP} return" in legs[0], legs
    for v in ("", "mppi", "SAME"):
        run, _ = _dry(MPPI_A3="g", CELLS="mppi_navfn", BLOCKS="1", RETURN=v)
        assert run.returncode == 2 and "bad RETURN" in run.stdout, v
