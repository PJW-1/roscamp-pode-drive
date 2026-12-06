"""G9 README용: 판마다 bag 사건 기록을 events.tsv로, 물체 판은 참 자세 · 물체 틈 요약을 찍는다. 판정 도구 함수만 쓴다."""
import json, math, sys
from pathlib import Path
SC = "/mnt/c/Users/pjw/ros2camp/wt/w6-tt75fix/results/2026-12-06/cleaner_static_v3_gz/scripts"
sys.path.insert(0, SC)
import analyze, scenes
R = Path.home() / "gz_runs/cleaner_v3_gz"
OUT = Path(sys.argv[1])
for name in sys.argv[2:]:
    d = R / name
    topics = ["/central/events", "/pode3/sim/truth", "/pode3/FollowWall/static_watch", "/pode3/state"]
    bag = analyze.read_bag(d / "bag", topics)
    pairs = [(t, analyze._stamp(m.header.stamp)) for t, m in bag["/pode3/sim/truth"]]
    clock = analyze.SimClock(pairs)
    truth = [(analyze._stamp(m.header.stamp), m.pose.pose.position.x, m.pose.pose.position.y,
              analyze._yaw(m.pose.pose.orientation)) for _, m in bag["/pode3/sim/truth"]]
    events = [(analyze._stamp(m.stamp) or clock(t), m.code, m.source, m.detail) for t, m in bag["/central/events"]]
    watch = [(clock(t), m.obstacle, m.suspect, m.no_progress) for t, m in bag["/pode3/FollowWall/static_watch"]]
    tt = [s[0] for s in truth]

    def pose(t):
        import bisect
        k = min(max(bisect.bisect_left(tt, t), 0), len(tt) - 1)
        return truth[k]
    with open(OUT / f"{name}_events.tsv", "w") as fo:
        fo.write("# i\tt_sim\tcode\tsource\tdetail\tpode3_truth_x\tpode3_truth_y\n")
        for i, (t, c, s, dd) in enumerate(events):
            p = pose(t)
            fo.write(f"{i}\t{t:.3f}\t{c}\t{s}\t{dd}\t{p[1]:.3f}\t{p[2]:.3f}\n")
    # static_watch 바뀜(obstacle, suspect, no_progress)
    with open(OUT / f"{name}_watch_changes.tsv", "w") as fo:
        fo.write("# t_sim\tobstacle\tsuspect\tno_progress\n")
        prev = None
        for t, o, s, n in watch:
            if (o, s, n) != prev:
                fo.write(f"{t:.3f}\t{o}\t{s}\t{n}\n")
                prev = (o, s, n)
    b = scenes.board_of(name)
    sc = scenes.SCENES.get(b.scene)
    if sc is None:
        continue
    mover = [json.loads(x) for x in (d / "board_mover.jsonl").read_text().splitlines() if x.strip()]
    models = [r for r in mover if r.get("ev") == "model"]
    obj = {"shape": sc.shape, "xy": (models[0]["x"], models[0]["y"])}
    m0, m1 = models[0]["t"], models[-1]["t"]
    spans, cur, least, tl = [], None, math.inf, None
    for t, x, y, yaw in truth:
        if not (m0 <= t <= m1):
            continue
        g, inside = analyze.object_gap(obj, x, y, yaw)
        if g < least:
            least, tl = g, (t, x, y, yaw)
        hit = inside or g < analyze.CONTACT_M
        if hit and cur is None:
            cur = [t, t, g]
        elif hit:
            cur[1] = t
            cur[2] = min(cur[2], g)
        elif cur is not None:
            spans.append(cur)
            cur = None
    if cur:
        spans.append(cur)
    sp = analyze.speeds(truth)
    stills = []
    for a, bb in analyze.still_spans(sp, m0, m1):
        gs = [analyze.object_gap(obj, x, y, yaw)[0] for t, x, y, yaw in truth if a <= t <= bb]
        if gs and min(gs) <= 0.30:
            p = pose(a)
            stills.append((round(a, 2), round(bb, 2), round(min(gs) * 1000, 1), round(p[1], 3), round(p[2], 3)))
    s = {"run": name, "model_first": m0, "model_last": m1,
         "min_gap_mm_while_model": round(least * 1000, 1),
         "min_gap_at_t_x_y_yaw": [round(v, 3) for v in tl] if tl else None,
         "contact_spans_t0_t1_mingap_mm": [[round(a, 2), round(bb, 2), round(g * 1000, 1)] for a, bb, g in spans],
         "stills_within_0.30m_t0_t1_mingap_mm_x_y": stills}
    print(json.dumps(s), flush=True)
