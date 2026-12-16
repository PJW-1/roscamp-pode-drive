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
ko=[x[0] for x in od]; km=[x[0] for x in mo]; rows=[]
for s in sc:
    t=s[0]; i=bisect.bisect_right(ko,t)-1; j=bisect.bisect_right(km,t)-1
    if i<0 or j<0: continue
    o,m=od[i],mo[j]; ax=m[1]+o[1]*math.cos(m[3])-o[2]*math.sin(m[3]); ay=m[2]+o[1]*math.sin(m[3])+o[2]*math.cos(m[3]); aa=w(m[3]+o[3])
    if not(0.62<ax<1.6 and ay>0.80 and abs(aa)>2.5): continue
    a=s[1]+s[2]*np.arange(len(s[3]))+math.pi; k=np.isfinite(s[3])&(s[3]>.05)&(s[3]<2.6)
    P=np.c_[s[3][k]*np.cos(a[k])-.017,s[3][k]*np.sin(a[k])]
    best=min((minimize(cost,q,args=(P,),method='Nelder-Mead',options=dict(initial_simplex=[q,(q[0]+.03,q[1],q[2]),(q[0],q[1]+.02,q[2]),(q[0],q[1],q[2]+.08)],maxiter=120)) for q in [(ax,ay,aa),(ax,ay-.03,aa),(ax-.05,ay-.02,aa),(ax+.05,ay-.02,aa)]),key=lambda r:r.fun)
    # 차체 좌(선반)·우(벽) 옆면에서 라이다 점까지
    q=P[(P[:,0]>-.09)&(P[:,0]<.04)]
    L=q[q[:,1]>0][:,1]; Rr=-q[q[:,1]<0][:,1]
    rows.append((t,ax,ay,aa,*best.x,L.min() if len(L) else np.nan,Rr.min() if len(Rr) else np.nan))
g=[];
for r in rows:
    if g and r[0]-g[-1][-1][0]<4: g[-1].append(r)
    else: g.append([r])
for p in g:
    if len(p)<15: continue
    a=np.array(p); print(f'{name} {time.strftime("%H:%M:%S",time.localtime(a[0,0]))}  n={len(a)}')
    for lo,hi in((1.3,1.6),(1.0,1.3),(0.85,1.0),(0.7,0.85)):
        z=a[(a[:,1]>=lo)&(a[:,1]<hi)]
        if len(z): print(f'   x {lo}~{hi}: AMCL y {z[:,2].mean():.3f} | 실제 y {z[:,5].mean():.3f}(최소 {z[:,5].min():.3f}) | 옆 오차 {100*(z[:,2]-z[:,5]).mean():+.1f} cm | x 오차 {100*(z[:,1]-z[:,4]).mean():+.1f} cm | 방향 오차 {math.degrees(np.mean([w(q) for q in z[:,3]-z[:,6]])):+.1f}° | 선반까지 {np.nanmin(z[:,7]):.3f} 벽까지 {np.nanmin(z[:,8]):.3f}')
