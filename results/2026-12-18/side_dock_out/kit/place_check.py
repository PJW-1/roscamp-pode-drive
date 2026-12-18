import math, time, yaml, numpy as np, cv2, rclpy
from rclpy.qos import qos_profile_sensor_data as S, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from fleet_interfaces.msg import RobotState
import os
M=os.environ["IT_REPO"]+"/tools/real_pode/maps/"; y=yaml.safe_load(open(M+"arena_v7_fine.yaml")); im=cv2.imread(M+y["image"],0)
res=y["resolution"]; ox,oy=y["origin"][:2]; H,W=im.shape; dist=cv2.distanceTransform((im>100).astype(np.uint8),cv2.DIST_L2,5)*res
rclpy.init(); n=rclpy.create_node("place_probe_1218"); d={}
for r in ("pode1","pode2","pode3"):
    n.create_subscription(LaserScan,f"/{r}/scan",lambda m,r=r:d.__setitem__((r,"s"),m),S)
    n.create_subscription(RobotState,f"/{r}/state",lambda m,r=r:d.__setitem__((r,"st"),m),S)
    n.create_subscription(PoseWithCovarianceStamped,f"/{r}/amcl_pose",lambda m,r=r:d.__setitem__((r,"a"),m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
bad=0
e=time.time()+14
while time.time()<e and len(d)<9: rclpy.spin_once(n,timeout_sec=.2)
def score(s,x,yy,t,off):
    a=s.angle_min+np.arange(len(s.ranges))*s.angle_increment+t+off; r=np.array(s.ranges); k=np.isfinite(r)&(r>.08)&(r<2.5)
    u=((x+r[k]*np.cos(a[k])-ox)/res).astype(int); v=H-1-((yy+r[k]*np.sin(a[k])-oy)/res).astype(int); ok=(u>=0)&(u<W)&(v>=0)&(v<H)
    return float((np.where(ok,dist[np.clip(v,0,H-1),np.clip(u,0,W-1)],9)<.04).mean()), int(k.sum())
away=0
for r in ("pode1","pode2","pode3"):
    st=d.get((r,"st")); s=d.get((r,"s")); a=d.get((r,"a"))
    if st: print(r,st.state,f"pose ({st.pose.x:.3f},{st.pose.y:.3f},{math.degrees(st.pose.theta):.0f}°) batt {st.battery:.0f} detail '{st.detail}' lock {st.lock}")
    else: print(r,"state 없음")
    if a: c=a.pose.covariance; print("   amcl",f"{a.pose.pose.position.x:.3f},{a.pose.pose.position.y:.3f} sd {c[0]**.5:.3f},{c[7]**.5:.3f}")
    # 자리(away)와 위치 값(bad)을 따로 본다: 자리에 없으면 위치를 넣어도 안 된다
    sx={"pode1":.38,"pode2":.12,"pode3":.64}[r]
    if s and score(s,0,0,0,0)[1]>=200:
        out={}
        for x in (.12,.38,.64):
            out[x]=max(score(s,x+dx,.103+dy,math.pi/2+math.radians(t),math.pi)[0] for dx in(-.04,0,.04) for dy in(-.04,0,.04) for t in(-8,0,8))
        here=out[sx]>=.9 and out[sx]==max(out.values()); away+=not here
        print("   자리 스캔",*(f"x{x}:{v:.2f}" for x,v in out.items()),"→","제자리" if here else "제자리 아님")
        v=dist_m=9.
        if a:
            q=a.pose.pose; t=2*math.atan2(q.orientation.z,q.orientation.w); v=score(s,q.position.x,q.position.y,t,math.pi)[0]; dist_m=math.hypot(q.position.x-sx,q.position.y-.103)
            print(f'   지금 추정 자리의 스캔 점수 {v:.2f}, 자리와 차이 {dist_m*100:.1f} cm')
        bad+=not (v>=.9 and dist_m<=.06)
    else: print("   쓸 수 있는 scan 없음"); away+=1
import sys; sys.exit(2 if away else 1 if bad else 0)
