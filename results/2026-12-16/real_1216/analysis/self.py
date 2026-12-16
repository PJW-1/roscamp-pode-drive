import sys,math,time,bisect,yaml,numpy as np,glob,subprocess,os
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.optimize import minimize
B='/home/ane/ros2camp/wt/real-1216/tools/real_pode/maps/'
y=yaml.safe_load(open(B+'arena_v7_fine.yaml')); im=np.array(Image.open(B+y['image']).convert('L'))[::-1]
res=y['resolution']; ox,oy=y['origin'][:2]; df=distance_transform_edt(im>=90)*res
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
w=lambda a:(a+math.pi)%(2*math.pi)-math.pi
def dist(p,P):
    c,s=math.cos(p[2]),math.sin(p[2]); X=p[0]+c*P[:,0]-s*P[:,1]; Y=p[1]+s*P[:,0]+c*P[:,1]
    i=np.round((X-ox)/res-0.5).astype(int); j=np.round((Y-oy)/res-0.5).astype(int)
    ok=(i>=0)&(j>=0)&(i<df.shape[1])&(j<df.shape[0]); o=np.full(len(P),0.15); o[ok]=np.minimum(df[j[ok],i[ok]],0.15); return o
cost=lambda p,P:np.mean(np.minimum(dist(p,P),0.06))
name,ns,files=sys.argv[1],sys.argv[2],sys.argv[3:]
od,mo,sc=[],[],[]
for f in files:
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=f,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    ty={t.name:t.type for t in r.get_all_topics_and_types()}
    while r.has_next():
        n,d,t=r.read_next(); t/=1e9
        if n==f'/{ns}/odom': m=deserialize_message(d,get_message(ty[n])); od.append((t,m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation)))
        elif n==f'/{ns}/tf':
            for g in deserialize_message(d,get_message(ty[n])).transforms:
                if g.child_frame_id.endswith('odom'): mo.append((t,g.transform.translation.x,g.transform.translation.y,yaw(g.transform.rotation)))
        elif n==f'/{ns}/scan': m=deserialize_message(d,get_message(ty[n])); sc.append((t,m.angle_min,m.angle_increment,np.array(m.ranges,float)))

import os
T=lambda s:time.mktime(time.strptime("2026-12-"+s,"%Y-%m-%d %H:%M:%S") if 0 else time.strptime("2026-12-"+s,"%Y-%m-%d %H:%M:%S"))

ko=[x[0] for x in od]; km=[x[0] for x in mo]
def comp(m,o): return (m[0]+o[0]*math.cos(m[2])-o[1]*math.sin(m[2]),m[1]+o[0]*math.sin(m[2])+o[1]*math.cos(m[2]),w(m[2]+o[2]))
def lik(p,P,sig=.05,zh=.5,zr=.5,rmax=40.):
    # nav2 likelihood_field: 60빔, p^3 합
    Q=P[::max(1,len(P)//60)]; c,s=math.cos(p[2]),math.sin(p[2]); X=p[0]+c*Q[:,0]-s*Q[:,1]; Y=p[1]+s*Q[:,0]+c*Q[:,1]
    i=np.round((X-ox)/res-.5).astype(int); j=np.round((Y-oy)/res-.5).astype(int); ok=(i>=0)&(j>=0)&(i<df.shape[1])&(j<df.shape[0]); d=np.full(len(Q),2.); d[ok]=df[j[ok],i[ok]]
    return 1+np.sum((zh*np.exp(-d*d/(2*sig*sig))+zr/rmax)**3)

# 로봇에 붙어 다니는 점: 라이다 각도 칸마다 0.12 m 안 값이 주행 내내 나오는 비율과 거리 흔들림
A=np.arange(-180,180,3); H=[[] for _ in A]; M=0
for s in sc[::3]:
    r=s[3]; a=np.degrees([w(x) for x in (s[1]+s[2]*np.arange(len(r))+math.pi)]); M+=1
    for q in range(len(A)):
        z=r[(a>=A[q])&(a<A[q]+3)]; z=z[np.isfinite(z)&(z>.02)]
        if len(z): H[q].append(z.min())
out=[]
for q in range(len(A)):
    h=np.array(H[q]); n=h[h<.12]
    if len(n)>.8*M and n.std()<.006: out.append((int(A[q]),round(float(np.median(n)),3)))
tot=[np.isfinite(s[3]).sum() for s in sc[::10]]; 
print(name,f'스캔 {M}, 붙어 다니는 점 각도(0=앞, +왼쪽):거리',out if out else '없음',f'| 유효 빔 중앙값 {np.median(tot):.0f}/{len(sc[0][3])}')
