# 한 바퀴 bag에서 시간 · 멈춤 · 몸 둘레의 가장 가까운 라이다 거리 · 상자 자리를 뽑는다(읽기만): lap.py <bag> <ns> [시작 끝]
# 거리 0.0은 점이 몸 둘레 안에 찍혔다는 뜻이다. 접촉 여부는 이 값으로 정하지 않는다
import sys,math,numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
bag,ns=sys.argv[1:3]; r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag,storage_id="mcap"),rosbag2_py.ConverterOptions("cdr","cdr"))
ty={t.name:t.type for t in r.get_all_topics_and_types()}; want={f"/{ns}/{k}" for k in("scan","odom","cmd_vel","amcl_pose","tf")}&set(ty); r.set_filter(rosbag2_py.StorageFilter(topics=list(want)))
D={k:[] for k in want}
while r.has_next():
    n,d,t=r.read_next(); D[n].append((t*1e-9,d))
M=lambda n:[(t,de(d,get_message(ty[n]))) for t,d in D[n]]
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
od=[(t,m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation),m.twist.twist.linear.x,m.twist.twist.angular.z) for t,m in M(f"/{ns}/odom")]
mo=[]; tfo=[]
for t,m in M(f"/{ns}/tf"):
    for x in m.transforms:
        if x.header.frame_id.strip("/").endswith("map"): mo.append((t,x.transform.translation.x,x.transform.translation.y,yaw(x.transform.rotation)))
od=np.array(od); mo=np.array(mo)
W=[float(v) for v in sys.argv[3:5]] or [0,9e18]
mv=np.where(((abs(od[:,4])>.01)|(abs(od[:,5])>.05))&(od[:,0]>=W[0]-1)&(od[:,0]<=W[1]+.5))[0]; a,b=od[mv[0],0],od[mv[-1],0]
s=(od[:,0]>=a)&(od[:,0]<=b); dt=np.diff(od[s][:,0]); o=od[s]
print(f"움직인 시간 {b-a:.1f}초, 거리 {np.hypot(np.diff(o[:,1]),np.diff(o[:,2])).sum():.2f} m, 멈춤 {dt[(abs(o[:-1,4])<.01)&(abs(o[:-1,5])<.05)].sum():.1f}초, 제자리 회전 {dt[(abs(o[:-1,4])<.01)&(abs(o[:-1,5])>=.05)].sum():.1f}초, 후진 {dt[o[:-1,4]<-.01].sum():.1f}초")
def pose(t):
    i=min(np.searchsorted(od[:,0],t),len(od)-1); j=max(np.searchsorted(mo[:,0],t)-1,0); x,y,h=od[i,1:4]; X,Y,H=mo[j,1:4]
    return X+x*math.cos(H)-y*math.sin(H),Y+x*math.sin(H)+y*math.cos(H),H+h
near=[]; P=[]
for t,m in M(f"/{ns}/scan"):
    if not a-1<=t<=b+.5: continue
    R=np.array(m.ranges); A=math.pi+m.angle_min+np.arange(len(R))*m.angle_increment; k=np.isfinite(R)&(R>.05)&(R<1.5); x=R[k]*np.cos(A[k])-0.017; y=R[k]*np.sin(A[k])
    dx=np.maximum(np.maximum(x-.040,-.076-x),0); dy=np.maximum(abs(y)-.056,0); d=np.hypot(dx,dy); i=d.argmin(); X,Y,H=pose(t)
    near.append((d[i],t-a,X,Y,X+x[i]*math.cos(H)-y[i]*math.sin(H),Y+x[i]*math.sin(H)+y[i]*math.cos(H))); P.append(np.c_[X+x*math.cos(H)-y*math.sin(H),Y+x*math.sin(H)+y*math.cos(H)])
near.sort()
print("가장 가까웠던 거리(라이다 높이, 몸 둘레에서): "+", ".join(f"{100*q[0]:.1f} cm(t={q[1]:.0f}초, 로봇 x {100*q[2]:.0f}, 닿을 뻔한 곳 {100*q[4]:.0f},{100*q[5]:.0f})" for q in near[:1]))
P=np.concatenate(P); m=(P[:,0]>.4)&(P[:,0]<1.75)&(P[:,1]>.425)&(P[:,1]<.735); h,xe,ye=np.histogram2d(P[m,0],P[m,1],bins=[np.arange(.4,1.76,.02),np.arange(.42,.75,.02)])
for j in range(h.shape[1]-1,-1,-1): print(f"{100*ye[j]:3.0f} "+"".join("#" if v>=12 else "." for v in h[:,j]))
print("    x = 40 cm부터 2 cm씩")
near_by={}
for q in near:
    c=round(q[4]*100/12)*12; near_by[c]=min(near_by.get(c,9),q[0])
print("x 자리별 최소 거리 cm:",{k:round(100*v,1) for k,v in sorted(near_by.items()) if v<.06})
