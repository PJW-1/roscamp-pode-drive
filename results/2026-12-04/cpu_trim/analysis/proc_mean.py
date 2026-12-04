"""판별 프로세스 CPU 평균(top, 주문 창과 가는 길 구간 창)."""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import top_avg  # noqa: E402

NAMES = ["component_conta", "pode_fsm_node", "bringup", "sllidar_node", "joint_state_pub",
         "python3", "ros2", "robot_state_pub", "plan_keep"]


def row(tag, here):
    t = dict(l.split(": ", 1) for l in (here / f"table_{tag}.txt").read_text().splitlines() if ": " in l)
    a, b = t["window"].split("~")
    leg = t["legs"].split()[0].split("~")
    fr = top_avg.frames((here.parent / "robot" / f"top_{tag}.txt").read_text(errors="replace").splitlines())
    out = []
    for lab, (x, y) in (("주문 창", (a, b)), ("가는 길", leg)):
        sel = [f for f in fr[1:] if x <= f["t"] <= y and f["idle"] is not None]
        m = [sum(sum(v for (_, k), v in f["procs"].items() if k == n) for f in sel) / len(sel) for n in NAMES]
        tot = sum(sum(f["procs"].values()) for f in sel) / len(sel)
        idle = sum(f["idle"] for f in sel) / len(sel)
        out.append(f"{tag} | {lab} | {len(sel)} | {idle:.1f} | " + " | ".join(f"{v:.0f}" for v in m) + f" | {tot:.0f}")
    return out


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    print("판 | 창 | 칸 | idle 평균 | " + " | ".join(NAMES) + " | 합")
    for tag in sys.argv[1:]:
        print("\n".join(row(tag, here)))
