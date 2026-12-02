"""참고 판 R2(12_ref_person) 다시 돌기에서 pode3이 끼인 것 확인. python3 ref_stuck_check.py <판 폴더>
(1) 참 자세 몸 발자국이 바깥 벽과 겹친(틈 <= 0) 표본의 시각 범위, (2) 시각별 참 자세 · AMCL · odom · 명령.
"""
import sys, statistics, yaml
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import ref_check as R
A = R.A
run = Path(sys.argv[1])
bag = A.read_bag(run / "bag", ["/pode3/sim/truth"])
truth = bag["/pode3/sim/truth"]
off = statistics.median(t - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) for t, m in truth)
neg = []
for t, m in truth:
    x, y = m.pose.pose.position.x, m.pose.pose.position.y
    yaw = A.yaw_of(m.pose.pose.orientation)
    g, name = A.wall_gap(x, y, yaw)
    if g <= 0.0:
        neg.append((round(t - off, 2), round(g, 4), name, round(x, 3), round(y, 3), round(yaw, 2)))
print("samples", len(truth), "gap<=0", len(neg))
if neg:
    print("first", neg[0]); print("last", neg[-1]); print("min", min(neg, key=lambda r: r[1]))
    ts = [r[0] for r in neg]; print("span s", ts[0], ts[-1])
last = truth[-1][1].pose.pose.position; print("final pose", round(last.x, 3), round(last.y, 3))

meta = yaml.safe_load(open(run / "bag" / "metadata.yaml"))
tops = [t["topic_metadata"]["name"] for t in meta["rosbag2_bagfile_information"]["topics_with_message_count"]]
print([t for t in tops if "pode3" in t])
want = [t for t in ("/pode3/sim/truth", "/pode3/amcl_pose", "/pode3/odom", "/pode3/cmd_vel") if t in tops]
bag = A.read_bag(run / "bag", want)
tr = bag["/pode3/sim/truth"]
off = statistics.median(t - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) for t, m in tr)
def at(series, ts):
    """ts 뒤 첫 표본(없으면 마지막 표본)과 그 표본의 시뮬 시각. 시각을 같이 찍어 오래된 표본을 가려 본다."""
    best = None
    for t, m in series:
        if t - off >= ts:
            return round(t - off, 1), m
        best = (round(t - off, 1), m)
    return best if best is not None else (None, None)
for ts in (270, 280, 284, 286, 287, 288, 290, 295, 300, 305, 310, 320, 330, 340, 400, 600, 880):
    row = [ts]
    tt, m = at(tr, ts); p = m.pose.pose.position; row += ["truth@%s" % tt, round(p.x, 3), round(p.y, 3)]
    if "/pode3/amcl_pose" in bag:
        tt, m = at(bag["/pode3/amcl_pose"], ts)
        if m is not None: p = m.pose.pose.position; row += ["amcl@%s" % tt, round(p.x, 3), round(p.y, 3)]
    if "/pode3/odom" in bag:
        tt, m = at(bag["/pode3/odom"], ts)
        if m is not None: p = m.pose.pose.position; row += ["odom@%s" % tt, round(p.x, 3), round(p.y, 3), "v", round(m.twist.twist.linear.x, 3)]
    if "/pode3/cmd_vel" in bag:
        tt, m = at(bag["/pode3/cmd_vel"], ts)
        if m is not None:
            tw = getattr(m, "twist", m); row += ["cmd@%s" % tt, round(tw.linear.x, 3), round(tw.angular.z, 3)]
    print(*row)
