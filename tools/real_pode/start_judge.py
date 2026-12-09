#!/usr/bin/env python3
"""실물 로봇 launch 기록 하나로 G12(bt_navigator 켜는 순서)와 G11(시작 자리 확인)을 판정한다.

    python3 start_judge.py LOG --ns pode2 --slot P-1            # 맞는 자리에 놓고 그 자리 좌표로 띄운 판
    python3 start_judge.py LOG --ns pode3 --slot P-3 --swap     # 몸은 P-3, 시작 좌표는 다른 자리(자리 바꿈 판)

LOG는 로봇 ~/nav2fleet_real/logs/launch_HHMMSS.log(start.sh가 끝 줄 "log ..."로 알려 준다)를 PC로 가져온 것이다.
--slot은 로봇 몸이 실제로 서 있는 자리다. 자리 좌표는 pode_fsm loc_trust_ros.V7_SLOTS와 같다.

찾는 줄(ab591b4f 코드 그대로):
  G12  launch 쪽 start_order.py: "<server> is up after X s, starting <manager>", "<manager> startup succeeded".
       실패 표지: bringup 실패 넷(results/2026-12-06/bt_start_order/check_log.sh와 같다)과 start_order의 오류 줄.
  G11  pode_fsm(기본 INFO): "start pose check on", "start pose trusted: score S over N beams at (x, y, D deg)",
       "START_POSE_SUSPECT ...", "start pose recovery: AMCL set to P-n ...", "start pose recovery refused: ...",
       "START_POSE_RECOVERED ...".
판정 허용 오차는 Gazebo G11 판정(g11_judge.py)과 같다: 자리 0.05 m, 방향 5°.

끝 코드: 0 둘 다 합격, 1 하나라도 불합격, 3 불합격은 없고 판정 못 함이 있음, 2 인자 · 파일 오류.
"""
import argparse
import math
import re
import sys

SLOTS = {"P-1": (0.12, 0.10, 90.0), "P-2": (0.38, 0.10, 90.0), "P-3": (0.64, 0.10, 90.0)}
POS_TOL_M = 0.05
YAW_TOL_DEG = 5.0

PASS, FAIL, UNKNOWN = "합격", "불합격", "판정 못 함"

# bringup 실패 표지(check_log.sh와 같은 넷)와 start_order.py가 내는 오류 줄
G12_MARKERS = (
    "Error loading XML",
    "action server not available after waiting",
    "Failed to change state for node: bt_navigator",
    "Failed to bring up all requested nodes",
    "startup failed, resetting it",
    "reset failed too",
    "gave no answer",
    "could not be sent",
)
STACK_ENDED = "real_pode: a process ended, shutting everything down"

ANSI = re.compile(r"\x1b\[[0-9;]*m")
WHERE = r"\((-?[\d.]+), (-?[\d.]+), (-?\d+) deg\)"
TRUSTED = re.compile(r"start pose trusted: score ([\d.]+) over (\d+) beams at " + WHERE)
RECOVERY = re.compile(r"start pose recovery: AMCL set to (P-\d+)")
REFUSED = re.compile(r"start pose recovery refused: (.*?); stays stopped")


def yaw_diff(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def near(pose, slot) -> bool:
    x, y, deg = pose
    sx, sy, sdeg = SLOTS[slot]
    return math.hypot(x - sx, y - sy) <= POS_TOL_M and yaw_diff(deg, sdeg) <= YAW_TOL_DEG


def judge_g12(lines, ns):
    server = f"/{ns}/compute_path_keep"
    manager = f"/{ns}/lifecycle_manager_navigation"
    up = re.compile(re.escape(server) + r" is up after ([\d.]+) s, starting " + re.escape(manager))
    up_s = None
    succeeded = False  # 서버 확인 줄 뒤에 나온 startup succeeded만 센다
    early = False      # 서버 확인 줄보다 먼저 나온 startup succeeded(순서가 거꾸로)
    waits = 0
    markers = {}
    ended = False
    for ln in lines:
        m = up.search(ln)
        if m and up_s is None:
            up_s = float(m.group(1))
        if f"{manager} startup succeeded" in ln:
            if up_s is None:
                early = True
            else:
                succeeded = True
        if f"{server} or {manager}/manage_nodes is not up after" in ln:
            waits += 1
        for mk in G12_MARKERS:
            if mk in ln:
                markers[mk] = markers.get(mk, 0) + 1
        if STACK_ENDED in ln:
            ended = True
    info = {"up_after_s": up_s, "startup_succeeded": succeeded, "wait_warnings": waits,
            "markers": markers, "stack_ended": ended}
    if markers or ended:
        why = [f"{k} {v}줄" for k, v in markers.items()] + (["스택이 끝남"] if ended else [])
        return FAIL, "실패 표지: " + ", ".join(why), info
    if early:
        return FAIL, f"{manager} startup succeeded가 {server} 확인 줄보다 먼저 나왔다(켜는 순서를 입증하지 못함)", info
    if up_s is None and not succeeded:
        return UNKNOWN, f"{server} 기다림 결과 줄이 없다(기록이 잘렸거나 아직 켜는 중, 기다림 경고 {waits}줄)", info
    if up_s is None or not succeeded:
        miss = "is up after" if up_s is None else "startup succeeded"
        return UNKNOWN, f"'{miss}' 줄이 없다(기다림 경고 {waits}줄)", info
    return PASS, (f"{server} {up_s:.1f} s 뒤 보임 → {manager} startup succeeded, "
                  f"실패 표지 0, 기다림 경고 {waits}줄"), info


def g11_events(lines):
    """G11 줄을 나온 차례대로 (종류, 값)으로 바꾼다."""
    out = []
    for ln in lines:
        if "start pose check on" in ln:
            out.append(("on", None))
        m = TRUSTED.search(ln)
        if m:
            out.append(("trusted", (float(m.group(1)), int(m.group(2)),
                                    (float(m.group(3)), float(m.group(4)), float(m.group(5))))))
        if "START_POSE_SUSPECT" in ln and "stays LOCALIZING" in ln:
            out.append(("suspect", ln.split("START_POSE_SUSPECT", 1)[1].split(";", 1)[0].strip()))
        m = RECOVERY.search(ln)
        if m:
            out.append(("recovery", m.group(1)))
        m = REFUSED.search(ln)
        if m:
            out.append(("refused", m.group(1)))
        if "START_POSE_RECOVERED" in ln:
            out.append(("recovered", None))
    return out


def fmt_pose(p):
    return f"({p[0]:.2f}, {p[1]:.2f}, {p[2]:.0f} deg)"


def judge_g11(lines, slot, swap):
    ev = g11_events(lines)
    kinds = [k for k, _ in ev]
    trusted = [v for k, v in ev if k == "trusted"]
    info = {"events": kinds, "trusted": [{"score": s, "beams": n, "at": list(p)} for s, n, p in trusted]}
    if "on" not in kinds:
        return UNKNOWN, "'start pose check on' 줄이 없다(시작 자리 확인이 꺼졌거나 기록이 잘림)", info
    wrong = [v for k, v in ev if k == "recovery" and v != slot]
    if wrong:
        return FAIL, f"틀린 자리로 다시 놓음: AMCL set to {', '.join(wrong)} (몸은 {slot})", info
    refused = [v for k, v in ev if k == "refused"]
    off = [(s, p) for s, _, p in trusted if not near(p, slot)]  # 자리 밖 믿음은 어느 때든 실패(Gazebo L1)
    if not swap:
        if "suspect" in kinds or "recovery" in kinds or refused:
            what = [f"START_POSE_SUSPECT {v}" for k, v in ev if k == "suspect"]
            what += [f"recovery to {v}" for k, v in ev if k == "recovery"]
            what += [f"refused: {v}" for v in refused]
            return FAIL, "맞는 자리인데 의심이 났다(헛경보): " + "; ".join(what), info
        if not trusted:
            return UNKNOWN, "'start pose trusted' 줄이 없다(아직 LOCALIZING이거나 기록이 잘림)", info
        if off:
            return FAIL, f"{slot}이 아닌 자세를 믿음: {fmt_pose(off[0][1])} score {off[0][0]:.2f}", info
        score, beams, pose = trusted[0]
        return PASS, f"{slot} {fmt_pose(pose)}에서 믿음: score {score:.2f} / {beams} beams, 의심 0", info
    # 자리 바꿈 판: 의심 → 몸이 선 자리로 다시 놓음 → 그 자리에서 믿음 → RECOVERED
    first = next((k for k in kinds if k in ("trusted", "suspect")), None)
    if first is None:
        return UNKNOWN, "믿음 · 의심 줄이 하나도 없다(기록이 잘렸거나 아직 재는 중)", info
    if first == "trusted":
        score, _, pose = trusted[0]
        return FAIL, f"의심 없이 시작 좌표를 믿음: {fmt_pose(pose)} score {score:.2f}", info
    if refused:
        return FAIL, "다시 놓기 거절: " + "; ".join(refused), info
    if off:
        return FAIL, f"{slot}이 아닌 자세를 믿음: {fmt_pose(off[0][1])} score {off[0][0]:.2f}", info
    i_s = kinds.index("suspect")
    if "recovery" in kinds[:i_s]:
        return FAIL, "START_POSE_SUSPECT보다 먼저 다시 놓기 줄이 나왔다(순서가 틀림)", info
    if "recovery" not in kinds[i_s:]:
        return UNKNOWN, "START_POSE_SUSPECT 뒤 다시 놓기 줄이 없다(아직 고르는 중이거나 기록이 잘림)", info
    i_r = kinds.index("recovery", i_s)
    i_t = next((i for i in range(i_r + 1, len(kinds)) if kinds[i] == "trusted"), None)
    if i_t is None:
        return UNKNOWN, f"{slot}로 다시 놓은 뒤 'start pose trusted' 줄이 없다", info
    score, beams, pose = ev[i_t][1]
    if "recovered" not in kinds[i_t + 1:]:
        return FAIL, "다시 놓고 믿은 뒤 START_POSE_RECOVERED 줄이 없다(없거나 믿음보다 먼저 나옴)", info
    return PASS, (f"START_POSE_SUSPECT → AMCL set to {slot} → {fmt_pose(pose)}에서 믿음 "
                  f"(score {score:.2f} / {beams} beams) → START_POSE_RECOVERED"), info


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
    ap.add_argument("log")
    ap.add_argument("--ns", required=True, help="로봇 이름(pode1 · pode2 · pode3)")
    ap.add_argument("--slot", required=True, choices=sorted(SLOTS), help="로봇 몸이 실제로 선 자리")
    ap.add_argument("--swap", action="store_true", help="시작 좌표를 다른 자리로 준 자리 바꿈 판")
    a = ap.parse_args(argv)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", a.ns):
        print(f"bad --ns: {a.ns}", file=sys.stderr)
        return 2
    try:
        with open(a.log, encoding="utf-8", errors="replace") as f:
            lines = [ANSI.sub("", ln) for ln in f]
    except OSError as e:
        print(f"기록을 읽지 못했다: {e}", file=sys.stderr)
        return 2
    g12, g12_why, g12_info = judge_g12(lines, a.ns)
    g11, g11_why, g11_info = judge_g11(lines, a.slot, a.swap)
    mode = "swap" if a.swap else "normal"
    print(f"G12 {g12}: {g12_why}")
    print(f"G11({mode}) {g11}: {g11_why}")
    up = g12_info["up_after_s"]
    trusted = g11_info["trusted"]
    score = f"{trusted[-1]['score']:.2f}" if trusted else "-"  # 마지막 믿음 줄(자리 바꿈 판은 다시 놓은 뒤)
    print(f"== JUDGE ns={a.ns} slot={a.slot} mode={mode} G12={g12} G11={g11} "
          f"up_after_s={'-' if up is None else f'{up:.1f}'} score={score} log={a.log}")
    verdicts = (g12, g11)
    if FAIL in verdicts:
        return 1
    if UNKNOWN in verdicts:
        return 3
    return 0


if __name__ == "__main__":
    sys.exit(main())
