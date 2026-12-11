"""Headless repro of two traffic-layer questions on test/it-1212 (02e6cf69c), fleet_core only.

Run through run_repro.sh (no build needed), or by hand:
    REPRO_REPO=<test/it-1212 checkout> PYTHONPATH=<that checkout>/pc/fleet_core python3 repro_traffic.py [case]
case: q1 (call withdrawn while dispatch is closed), q1_open (same, dispatch open: control),
      q1_closed_only (dispatch closed, call kept), q1_real (orders on the board, the order core
      withdraws the call when the gate closes), q2 (basket-check Pode at the work station), all.

Uses the team's own test helpers (pc/fleet_core/test/test_manager.py: make, call, finish, report)
so the robots behave like the fleet_core tests: every move a robot gets succeeds at once.
Prints one line per tick of interest; the last line of each case is a VERDICT line.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.environ.get("REPRO_REPO") or os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "pc", "fleet_core", "test"))

from fleet_core.common.commands import CancelDispatchCmd, DispatchResult  # noqa: E402
from test_manager import O1, O2, call, drive, finish, make, send_out  # noqa: E402


def state(core, robot):
    m = core.traffic._robots[robot]
    t = core.traffic
    return (f"{robot}: phase={m.phase} dest={m.dest} node={m.node} called={m.called} "
            f"committed={t._committed(m)} goal={m.goal.end if m.goal else None} "
            f"held={sorted(core.zones.held_by(robot))} basket_check={m.basket_check}")


def events(out, robots):
    lines = []
    for c in out:
        name = type(c).__name__
        robot = getattr(c, "robot", None) or getattr(c, "robot_id", None)
        if name in ("EventOut",) or (robot in robots and name in (
                "MoveCmd", "MoveOrderCmd", "DockCmd", "DispatchResult")):
            lines.append(f"    out {c}")
    return lines


def run_q1(gate_closed: bool, withdraw: bool):
    """Two open WORK calls. r1 (P-1) takes the first and fills at W; r2 (P-2) answers the second and
    waits at W_Q (TO_WORK, called, not committed: it does not hold WORK_DOCK). Then the gate closes
    (or not) and call 1001 is withdrawn (or not), and r1 is shipped to OUTBOUND by name (a named
    dispatch is not gated). Does r2 go back to park, or drive on into the free work dock?"""
    core, now = make({"r1": "P-1", "r2": "P-2"})
    dock = core.site.stations[core._work].dock
    print(f"work station {core._work}, dock node {dock}, dock zone {core.site.nodes[dock].zone}")
    call(core, 1000)
    call(core, 1001)
    t = core.traffic._robots
    drive(core, ("r1", "r2"), lambda: sorted((t["r1"].node, t["r2"].node)) == ["W", "W_Q"]
          and "AT_STATION" in (t["r1"].phase, t["r2"].phase))
    for _ in range(5):
        finish(core, ("r1", "r2"), core.tick())
    t = core.traffic._robots
    filler = "r1" if t["r1"].phase == "AT_STATION" else "r2"
    waiter = "r2" if filler == "r1" else "r1"
    print(f"filler={filler} (at W), waiter={waiter} (at W_Q)")
    print("before:", state(core, filler))
    print("before:", state(core, waiter))
    mw = t[waiter]
    if not (mw.phase == "TO_WORK" and mw.called and not core.traffic._committed(mw)):
        print("VERDICT q1 SETUP_INVALID: the waiter is not an uncommitted TO_WORK Pode")
        return
    print("open_calls before:", core.traffic._open_calls)
    if gate_closed:
        core.set_dispatch_gate({"mode"})
        print("gate closed: dispatch_gate=", sorted(core.dispatch_gate))
    if withdraw:
        core._route(CancelDispatchCmd(1001))
        print("call 1001 withdrawn: open_calls=", core.traffic._open_calls)
    send_out(core, filler, 2000)
    print(f"{filler} released and called to OUTBOUND by name (goal 2000)")
    last = None
    visited, results = [t[waiter].node], []
    # DispatchResult is an inside command: _pump hands it to the orchestrator and tick() never returns
    # it (manager_route.py). Spy on that call to see whether call 1001 was answered.
    real = core.orchestrator.on_dispatch_result

    def spy(goal_id, success, robot_id, reason=""):
        results.append(DispatchResult(goal_id, success, robot_id, reason))
        return real(goal_id, success, robot_id, reason)
    core.orchestrator.on_dispatch_result = spy
    for i in range(300):
        now[0] += 0.5
        keepalive(core, ("r1", "r2"))
        out = core.tick()
        finish(core, ("r1", "r2"), out)
        m = t[waiter]
        if m.node != visited[-1]:
            visited.append(m.node)
        key = (m.node, m.phase, m.dest)
        if key != last:
            last = key
            print(f"tick {i} t={now[0]:.1f}:", state(core, waiter))
            for line in events(out, (waiter,)):
                print(line)
    m = t[waiter]
    print("end:", state(core, filler))
    print("end:", state(core, waiter))
    print("waiter nodes:", " -> ".join(visited))
    for r in results:
        print("    result", r)
    entered = dock in visited
    took = [r for r in results if r.goal_id == 1001 and r.success]
    tag = f"gate_closed={gate_closed} withdraw={withdraw}"
    print(f"VERDICT q1 {tag}: waiter {waiter} {'ENTERED THE WORK DOCK' if entered else 'never entered the work dock'}"
          f" (nodes {' -> '.join(visited)}), ends at {m.node} phase {m.phase};"
          f" call 1001 {'ACCEPTED by ' + took[0].robot_id if took else 'not accepted'};"
          f" open_calls={core.traffic._open_calls}")


def run_q1_real():
    """Same as q1, but the calls come from the order core (two orders on the board) and the call is
    withdrawn by the order core itself when the gate closes (orchestrator.on_dispatch_gate:
    "닫히면 정지처럼 열린 WORK 호출을 거두고"). The filler is then shipped by name, as the order core
    does after a fill (here sent directly with send_out, the arm is not simulated)."""
    core, now = make({"r1": "P-1", "r2": "P-2"}, [O1, O2])
    dock = core.site.stations[core._work].dock
    t = core.traffic._robots
    drive(core, ("r1", "r2"), lambda: sorted((t["r1"].node, t["r2"].node)) == ["W", "W_Q"]
          and "AT_STATION" in (t["r1"].phase, t["r2"].phase))
    for _ in range(5):
        finish(core, ("r1", "r2"), core.tick())
    filler = "r1" if t["r1"].phase == "AT_STATION" else "r2"
    waiter = "r2" if filler == "r1" else "r1"
    print(f"filler={filler} (at W), waiter={waiter} (at W_Q)")
    print("before:", state(core, filler))
    print("before:", state(core, waiter))
    print("open_calls before:", core.traffic._open_calls)
    core.set_dispatch_gate({"mode"})
    print("gate closed by the mode reason: dispatch_gate=", sorted(core.dispatch_gate),
          "open_calls now:", core.traffic._open_calls)
    send_out(core, filler, 2000)
    print(f"{filler} released and called to OUTBOUND by name (goal 2000)")
    visited = [t[waiter].node]
    last = None
    for i in range(300):
        now[0] += 0.5
        keepalive(core, ("r1", "r2"))
        out = core.tick()
        finish(core, ("r1", "r2"), out)
        m = t[waiter]
        if m.node != visited[-1]:
            visited.append(m.node)
        key = (m.node, m.phase, m.dest)
        if key != last:
            last = key
            print(f"tick {i} t={now[0]:.1f}:", state(core, waiter))
            for line in events(out, (waiter,)):
                print(line)
    m = t[waiter]
    print("end:", state(core, waiter))
    entered = dock in visited
    print(f"VERDICT q1_real: waiter {waiter} {'ENTERED THE WORK DOCK' if entered else 'never entered the work dock'}"
          f" (nodes {' -> '.join(visited)}), ends at {m.node} phase {m.phase}")


def keepalive(core, robots):
    """Every robot reports where it stands, so nobody goes COMM_LOST while time moves on."""
    for r in robots:
        m = core.traffic._robots[r]
        core.on_robot_state(r, m.x, m.y, m.yaw, "IDLE")


def run_q2():
    """r1 stands at the WORK dock after a restart (gate closed for recovery), gets basket check, the gate
    opens, an open call comes. Does r2 get called to the same WORK and wait at the entrance?"""
    core, now = make({"r1": "W", "r2": "P-2"})
    dock = core.site.stations[core._work].dock
    print(f"work station {core._work}, dock node {dock}, dock zone {core.site.nodes[dock].zone}")
    core.set_dispatch_gate({"recovery"})
    for _ in range(5):
        core.tick()
    core.set_basket_check("r1", True)
    core.set_dispatch_gate(set())
    print("after gate opens:", state(core, "r1"))
    call(core, 1000)
    last = None
    codes = {}
    for i in range(300):
        now[0] += 0.5
        keepalive(core, ("r1", "r2"))  # both keep reporting so neither goes COMM_LOST
        out = core.tick()
        finish(core, ("r2",), out)  # r1 never moves on its own: it waits for a person
        for c in out:
            if type(c).__name__ == "EventOut":
                key_ = (c.level, c.code, c.robot)
                codes[key_] = codes.get(key_, 0) + 1
        v2 = core.traffic.status_view("r2")
        key = (core.traffic._robots["r2"].node, core.traffic._robots["r2"].phase, v2["wait_zone"],
               v2["wait_robots"])
        if key != last:
            last = key
            print(f"tick {i} t={now[0]:.1f}:", state(core, "r2"),
                  f"wait_zone={v2['wait_zone']!r} wait_robots={v2['wait_robots']}")
            for line in events(out, ("r1", "r2")):
                print(line)
    print("all events in the 150 s wait (level, code, robot): count")
    for k in sorted(codes):
        print(f"    {k}: {codes[k]}")
    v1 = core.traffic.status_view("r1")
    v2 = core.traffic.status_view("r2")
    print("end:", state(core, "r1"), f"fault_reason={v1['fault_reason']}")
    print("end:", state(core, "r2"), f"wait_zone={v2['wait_zone']!r} wait_robots={v2['wait_robots']}")
    m2 = core.traffic._robots["r2"]
    # blocked = still heading to WORK, not at the dock, waiting for the WORK_DOCK zone r1 holds.
    # (wait_robots stays empty here: a queued Pode registers no want for the dock, see the output)
    blocked = (m2.phase == "TO_WORK" and m2.node != dock and v2["wait_zone"] == "WORK_DOCK"
               and "WORK_DOCK" in core.zones.held_by("r1"))
    print(f"VERDICT q2: r2 phase {m2.phase} at {m2.node} after {now[0]:.0f} s, "
          f"waits for {v2['wait_robots']} -> {'BLOCKED AT THE ENTRANCE' if blocked else 'not blocked'}")
    # then the operator reinstates r1 (basket EMPTY): does r2 get in?
    ok = core.reinstate("r1", "EMPTY", "repro: checked by hand")
    print("reinstate r1 EMPTY ->", ok, core.last_reinstate_code, core.last_reinstate_reason)
    for i in range(300):
        now[0] += 0.5
        keepalive(core, ("r1", "r2"))
        out = core.tick()
        finish(core, ("r1", "r2"), out)
        if core.traffic._robots["r2"].phase == "AT_STATION":
            break
    print("after reinstate:", state(core, "r1"))
    print("after reinstate:", state(core, "r2"))
    print(f"VERDICT q2 after reinstate: r2 phase {core.traffic._robots['r2'].phase}")


if __name__ == "__main__":
    case = sys.argv[1] if len(sys.argv) > 1 else "all"
    if case in ("q1", "all"):
        print("==== q1: dispatch closed, call withdrawn ====")
        run_q1(True, True)
    if case in ("q1_open", "all"):
        print("==== q1_open (control): dispatch open, call withdrawn ====")
        run_q1(False, True)
    if case in ("q1_closed_only", "all"):
        print("==== q1_closed_only: dispatch closed, call kept ====")
        run_q1(True, False)
    if case in ("q1_real", "all"):
        print("==== q1_real: two orders, the order core withdraws the call when the gate closes ====")
        run_q1_real()
    if case in ("q2", "all"):
        print("==== q2: basket-check Pode at the work station ====")
        run_q2()
