"""진단: 붙어 서기마다 운반 로봇 · pode3 참 자세를 2 s 간격으로 찍는다(판정에 안 씀)."""
import json, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import tuck_judge as tj
run = Path(sys.argv[1]); res = json.loads(Path(sys.argv[2]).read_text(encoding="utf-8"))
rec = tj.read_record(run)
truth, state, pairs = tj.read_bag(run, ["pode1", "pode2", "pode3"])
for w in res["tucks"]:
    if not w["ok"]:
        continue
    car = w["carrier"]; t0, t1 = w["window2"]
    print(f"#{w['goal_id']} target {w['target'][:2]} carrier {car} window {t0:.1f}..{t1:.1f} stand {w['stand']} leave {w['leave']}")
    last = -9
    for (t, x, y, yaw) in truth[car]:
        if t0 <= t <= t1 and t - last >= 2.0:
            last = t
            c = min(truth["pode3"], key=lambda r: abs(r[0] - t))
            print(f"  t {t:6.1f}  {car} ({x:.3f}, {y:.3f})  pode3 ({c[1]:.3f}, {c[2]:.3f})")
    ev = [r for r in rec if r.get("out") in ("MoveCmd", "MoveOrderCmd", "DockCmd", "RetreatCmd") and r.get("robot") == car and t0 - 30 <= r["t"] <= t1]
    for r in ev:
        print(f"  cmd {r['t']:.1f} {r['out']} {r.get('target_id')} ({r.get('x')}, {r.get('y')})")
