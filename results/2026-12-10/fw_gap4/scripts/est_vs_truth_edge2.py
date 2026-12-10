"""2번 다리(동남쪽 모서리) 추정 자세(tf map->odom * odom->base) 대 참 자세, FollowWall 오차와 옮긴 양, cmd_vel. 판 이름(2_N 3_N)을 인자로 준다."""
import importlib.util, math, os, sys
from pathlib import Path
import numpy as np
spec=importlib.util.spec_from_file_location("G",str(Path(__file__).resolve().parent / "analyze_gap4.py")); G=importlib.util.module_from_spec(spec); spec.loader.exec_module(G)
A=G._old()
def yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
for run in sys.argv[1:]:
    p=Path(os.environ.get("R", str(Path.home() / "gz_runs/fw_gap4_1210"))) / run
    bag=A.read_bag(p/"bag",["/central/events","/pode3/tf","/pode3/sim/truth","/pode3/FollowWall/state","/pode3/cmd_vel","/pode3/amcl_pose"])
    m2o=[];o2b=[]
    for t,m in bag["/pode3/tf"]:
        for tr in m.transforms:
            v=(t,tr.transform.translation.x,tr.transform.translation.y,yaw(tr.transform.rotation))
            if tr.header.frame_id.endswith("map") and tr.child_frame_id.endswith("odom"): m2o.append(v)
            elif tr.header.frame_id.endswith("odom") and tr.child_frame_id.endswith("base_footprint"): o2b.append(v)
    print(run,"tf map->odom",len(m2o),"odom->base",len(o2b),"amcl_pose",len(bag["/pode3/amcl_pose"]))
    def last(seq,t):
        ts=[s[0] for s in seq]; k=int(np.searchsorted(ts,t))-1
        return seq[k] if k>=0 else None
    truth=[(t,m.pose.pose.position.x,m.pose.pose.position.y,A.yaw_of(m.pose.pose.orientation)) for t,m in bag["/pode3/sim/truth"]]
    clean=[(t,m) for t,m in bag["/central/events"] if m.code.startswith("CLEAN")]
    for i,(t0,m) in enumerate(clean):
        if m.code!="CLEAN_SENT" or not m.detail.startswith("edge 2"): continue
        t1=next((t2 for t2,m2 in clean[i+1:] if m2.code in A.LEG_ENDS), t0+600)
        for t,st in A.within(bag["/pode3/FollowWall/state"], t0+2.0, t1):
            k=int((t-t0)*20)
            if k%5: continue
            a=last(m2o,t); b=last(o2b,t); tr=last(truth,t); c=last(bag["/pode3/cmd_vel"],t)
            if not (a and b and tr): continue
            ca,sa=math.cos(a[3]),math.sin(a[3])
            ex=a[1]+ca*b[1]-sa*b[2]; ey=a[2]+sa*b[1]+ca*b[2]; eyaw=a[3]+b[3]
            dyaw=math.degrees(math.atan2(math.sin(eyaw-tr[3]),math.cos(eyaw-tr[3])))
            print("  t+%5.2f truth (%.4f,%.4f,%6.1f°) est-truth dx %+5.1f dy %+5.1f mm dyaw %+5.2f° | map->odom age %.2f s | fw meas %.4f exp %.4f err %+5.1f shift %+5.1f | v %.3f w %.3f" % (
              t-t0,tr[1],tr[2],math.degrees(tr[3]),(ex-tr[1])*1000,(ey-tr[2])*1000,dyaw,t-a[0],st.measured_dist,st.expected_dist,st.error*1000,st.applied_shift*1000,c[1].linear.x if c else float('nan'),c[1].angular.z if c else float('nan')))
