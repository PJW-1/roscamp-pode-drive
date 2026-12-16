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

rows=[]
for s in sc:
    t=s[0]
    if not t1<=t<=t2: continue
    i=bisect.bisect_right(ko,t)-1; j=bisect.bisect_right(km,t)-1; a0=comp(mo[j][1:],od[i][1:])
    a=s[1]+s[2]*np.arange(len(s[3]))+math.pi; k=np.isfinite(s[3])&(s[3]>.05)&(s[3]<2.6); P=np.c_[s[3][k]*np.cos(a[k])-.017,s[3][k]*np.sin(a[k])]
    b=min((minimize(cost,q,args=(P,),method='Nelder-Mead',options=dict(initial_simplex=[q,(q[0]+.03,q[1],q[2]),(q[0],q[1]+.02,q[2]),(q[0],q[1],q[2]+.08)],maxiter=200)) for q in [a0,(a0[0],a0[1]-.03,a0[2])]),key=lambda r:r.fun).x
    c,sn=math.cos(b[2]),math.sin(b[2]); X=b[0]+c*P[:,0]-sn*P[:,1]; Y=b[1]+sn*P[:,0]+c*P[:,1]
    if not .8<b[0]<1.45: continue
    f=(abs(X-b[0])<.35)&(abs(X-b[0])>.07); N=Y[f&(Y>b[1]+.055)&(Y<b[1]+.16)]; S=Y[f&(Y<b[1]-.055)&(Y>b[1]-.16)]
    if len(N)>5 and len(S)>5: rows.append((np.median(N),np.median(S),np.mean(dist(b,P)<.02)))
r=np.array(rows); print(f'{name}: 북쪽 벽 y {np.median(r[:,0]):.3f}, 진열대 북쪽 면 y {np.median(r[:,1]):.3f}, 통로 폭 {np.median(r[:,0]-r[:,1]):.3f} m (n={len(r)}), 2 cm 안에 맞은 점 {np.median(r[:,2]):.2f}')
