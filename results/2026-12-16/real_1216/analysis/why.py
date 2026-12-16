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
t1=T(os.environ["A"]); t2=t1+float(os.environ["N"])
ko=[x[0] for x in od]; km=[x[0] for x in mo]
def comp(m,o): return (m[0]+o[0]*math.cos(m[2])-o[1]*math.sin(m[2]),m[1]+o[0]*math.sin(m[2])+o[1]*math.cos(m[2]),w(m[2]+o[2]))
def lik(p,P,sig=.05,zh=.5,zr=.5,rmax=40.):
    # nav2 likelihood_field: 60빔, p^3 합
    Q=P[::max(1,len(P)//60)]; c,s=math.cos(p[2]),math.sin(p[2]); X=p[0]+c*Q[:,0]-s*Q[:,1]; Y=p[1]+s*Q[:,0]+c*Q[:,1]
    i=np.round((X-ox)/res-.5).astype(int); j=np.round((Y-oy)/res-.5).astype(int); ok=(i>=0)&(j>=0)&(i<df.shape[1])&(j<df.shape[0]); d=np.full(len(Q),2.); d[ok]=df[j[ok],i[ok]]
    return 1+np.sum((zh*np.exp(-d*d/(2*sig*sig))+zr/rmax)**3)
rows=[];last=None
for s in sc:
    t=s[0]
    if not t1<=t<=t2: continue
    i=bisect.bisect_right(ko,t)-1; j=bisect.bisect_right(km,t)-1; o=od[i][1:]; m=mo[j][1:]; a0=comp(m,o)
    a=s[1]+s[2]*np.arange(len(s[3]))+math.pi; k=np.isfinite(s[3])&(s[3]>.05)&(s[3]<2.6); P=np.c_[s[3][k]*np.cos(a[k])-.017,s[3][k]*np.sin(a[k])]
    b=min((minimize(cost,q,args=(P,),method='Nelder-Mead',options=dict(initial_simplex=[q,(q[0]+.03,q[1],q[2]),(q[0],q[1]+.02,q[2]),(q[0],q[1],q[2]+.08)],maxiter=150)) for q in [a0,(a0[0],a0[1]-.03,a0[2]),(a0[0]-.05,a0[1]-.02,a0[2]),(a0[0]+.05,a0[1]-.02,a0[2])]),key=lambda r:r.fun)
    far=np.mean(dist(b.x,P)>.06); rows.append((t,o,a0,tuple(b.x),lik(a0,P),lik(b.x,P),far,j,len(P),P))
print(name); r0=rows[0]; cr=cm=0.; pj=None
for n,r in enumerate(rows):
    if n:
        cr+=w(r[1][2]-rows[n-1][1][2]); cm+=w(r[3][2]-rows[n-1][3][2])
    if n%4==0 or r[7]!=pj: print(time.strftime('%H:%M:%S',time.localtime(r[0]))+('%.1f'%(r[0]%1))[1:],'보정' if r[7]!=pj else '    ','실제 x %.2f y %.3f %6.1f | AMCL 방향오차 %+5.1f 옆 %+4.1fcm | 누적 회전 odom %+6.1f 라이다 %+6.1f 차 %+5.1f | 점수 AMCL %.2f 실제 %.2f (비 %.2f) | 지도밖 점 %2d%% 빔 %d'%(r[3][0],r[3][1],math.degrees(w(r[3][2])),math.degrees(w(r[2][2]-r[3][2])),100*(r[2][1]-r[3][1]),math.degrees(cr),math.degrees(cm),math.degrees(cr-cm),r[4],r[5],r[5]/r[4],100*r[6],r[8]))
    pj=r[7]
