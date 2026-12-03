"""앞 벽 보정(front_wall)이 어디서 걸렸나: bag의 /pode3/FollowWall/front_state와 참 자세로 센다(11.8.16).

사용: python3 front_check.py <판 폴더>...   판마다 JSON 한 줄.
  - far: 몸 중심(참 자세)이 바깥 벽 넷에서 모두 0.2 m 넘게 떨어진 표본. far 가운데 applied_shift != 0인 비율을
    11.2 기준 3과 같은 문턱(5 %)으로 본다.
  - front_state 토픽이 없는 판(front를 켜지 않음)은 samples 0으로 낸다.
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import stub_split as S  # noqa: E402

A = S.A
FAR = 0.2
TOPIC = "/pode3/FollowWall/front_state"


def check(run: Path) -> dict:
    out = {"run": run.name}
    bag = A.read_bag(run / "bag", [TOPIC, "/pode3/sim/truth"])
    states = bag[TOPIC]
    truth_raw = bag["/pode3/sim/truth"]
    out["samples"] = len(states)
    if not states:
        return out
    if not truth_raw:
        raise RuntimeError("no /pode3/sim/truth in the bag")
    pose = lambda m: (m.pose.pose.position.x, m.pose.pose.position.y, A.yaw_of(m.pose.pose.orientation))  # noqa: E731
    truth = S.Track([(S.stamp(m), *pose(m)) for _, m in truth_raw])
    seen = nonzero = far = far_nonzero = 0
    biggest = 0.0
    where = []
    for _, m in states:
        x, y, _ = truth.at(S.stamp(m))
        gap = min(x - A.X0, A.X1 - x, y - A.Y0, A.Y1 - y)
        on = m.applied_shift != 0.0
        seen += bool(m.wall_seen)
        nonzero += on
        biggest = max(biggest, abs(m.applied_shift))
        if gap > FAR:
            far += 1
            far_nonzero += on
            if on and len(where) < 5:
                where.append([round(x, 3), round(y, 3)])
    out.update(wall_seen=seen, shift_nonzero=nonzero, shift_abs_max_mm=round(biggest * 1000, 1),
               far_samples=far, far_shift_nonzero=far_nonzero,
               far_shift_nonzero_frac=round(far_nonzero / far, 4) if far else None,
               far_shift_first_places=where)
    return out


if __name__ == "__main__":
    failed = 0
    for arg in sys.argv[1:]:
        try:
            print(json.dumps(check(Path(arg)), ensure_ascii=False))
        except Exception as ex:
            failed = 1
            print(json.dumps({"run": Path(arg).name, "error": f"{type(ex).__name__}: {ex}"}, ensure_ascii=False))
            print(f"{arg}: {type(ex).__name__}: {ex}", file=sys.stderr)
    sys.exit(failed)
