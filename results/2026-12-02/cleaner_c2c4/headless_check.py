"""관제 계획만으로 본 가장자리 다리 차례와 다리 시작 회전 각(보고서 11.8, Gazebo 아님).
교통 층(test_zone_cleaning의 World)에 다리마다 Nav2가 멈추는 자리(끝 0.05 m 앞, 물러나기는 0.02 m 앞)를
넣고, 가장 가까운 바깥 벽 쪽으로 off만큼 옮겨 끝낸다. 다리 시작 회전은 멈춘 방향과 다음 경로 0.10 m 앞 점의
각이고, 0.70 rad를 넘는 만큼 제자리에서 돈다고 본다(RPP rotate_to_heading).
python3 headless_check.py   (출구 꼬리 켬·끔 x 벽 쪽 0, 1, 2 cm)"""
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "pc/fleet_core"), str(ROOT / "pc/fleet_core/test")]
from fleet_core.common.commands import MoveCmd, RetreatCmd  # noqa: E402
from fleet_core.traffic.zone import cleaning  # noqa: E402
from fleet_core.traffic.zone.cleaning import BACK, EDGE, EDGE_BACK  # noqa: E402
from test_zone_clean_edge import _lines_done, _world  # noqa: E402
from test_zone_clean_edge_exit import _dense, _toward_wall  # noqa: E402
from test_zone_cleaning import CLEANER_NAME  # noqa: E402

ROT_MIN, W_MAX, ACC, LOOK = 0.70, 1.0, 3.2, 0.10
STOP = {EDGE: 0.05, EDGE_BACK: 0.02}


def spin_time(turn):
    if turn <= 0:
        return 0.0
    ramp = W_MAX / ACC
    a_ramp = 0.5 * ACC * ramp * ramp
    return math.sqrt(2 * turn / ACC) if turn <= a_ramp else ramp + (turn - a_ramp) / W_MAX


def stop_on(plan, path, stop_m):
    d = _dense(path, plan.radius)
    i = next(i for i, p in enumerate(d) if math.dist(p, d[-1]) <= stop_m)
    a, b = d[max(i - 1, 0)], d[i]
    return b, math.atan2(b[1] - a[1], b[0] - a[0])


def carrot_angle(plan, path, here, yaw, reverse):
    d = _dense([here, *[p[:2] for p in path]], plan.radius)
    c = next((p for p in d if math.dist(p, here) >= LOOK), d[-1])
    face = yaw + (math.pi if reverse else 0.0)
    return abs(math.remainder(math.atan2(c[1] - here[1], c[0] - here[0]) - face, math.tau))


def run(tails: bool, off: float) -> str:
    keep = cleaning.CleanPlan._exit
    if not tails:
        cleaning.CleanPlan._exit = lambda self, pts: pts
    try:
        w = _world()
    finally:
        cleaning.CleanPlan._exit = keep
    job = _lines_done(w)
    plan = w.t._clean_plan
    rows, yaw, here, last = [], None, None, None
    for _ in range(20):
        w.step()
        if job.stage == BACK:
            break
        cmds = [o for o in w.out if isinstance(o, (MoveCmd, RetreatCmd)) and o.robot == CLEANER_NAME]
        leg, cmd = job.leg, cmds[-1]
        if cmd.goal_id == last:
            rows.append(f"새 명령 없음(단계 {job.stage}, 다리 {leg.kind if leg else None})")
            break
        last = cmd.goal_id
        rev = leg.kind == EDGE_BACK
        name = f"{leg.kind} {leg.line}" + (" 마치기" if leg.target == cleaning.EDGE_END else "")
        turn = carrot_angle(plan, cmd.path, here, yaw, rev) if here is not None else 0.0
        stop, tangent = stop_on(plan, cmd.path, STOP[leg.kind])
        here = _toward_wall(plan, stop, off) if leg.kind == EDGE else stop
        yaw = tangent + (math.pi if rev else 0.0)
        rows.append(f"{name}: 시작 각 {math.degrees(turn):5.1f}° 돌기 {spin_time(turn - ROT_MIN):.2f} s, "
                    f"멈춤 ({here[0]:.3f}, {here[1]:.3f}) on_edge {plan.on_edge(here)}")
        w.pos[CLEANER_NAME] = here
        w.report()
        w.finish(cmd.goal_id)
    backs = len(w.events("CLEAN_EDGE_BACK"))
    return "\n".join([f"== 꼬리 {'켬' if tails else '끔'}, 벽 쪽 {off * 100:.0f} cm: 물러나기 사건 {backs}",
                      *("  " + r for r in rows)])


if __name__ == "__main__":
    for tails in (False, True):
        for off in (0.0, 0.01, 0.02):
            print(run(tails, off))
