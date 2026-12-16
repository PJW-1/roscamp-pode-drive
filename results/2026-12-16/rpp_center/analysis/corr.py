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

import subprocess
# 판 전체 스캔을 C++ 계산에 넣고, 급행 안에서는 지도 맞춤(실제 자리)과 견준다
lines=[];keep=[]
for s in sc:
    i=bisect.bisect_right(ko,s[0])-1; j=bisect.bisect_right(km,s[0])-1
    if i<0 or j<0: continue
    a=s[1]+s[2]*np.arange(len(s[3]))+math.pi; k=np.isfinite(s[3])&(s[3]>.02)&(s[3]<.6); P=np.c_[s[3][k]*np.cos(a[k])-.017,s[3][k]*np.sin(a[k])]
    lines.append('%.3f %d '%(s[0],len(P))+' '.join('%.4f %.4f'%tuple(p) for p in P)); keep.append((s,comp(mo[j][1:],od[i][1:])))
t0=time.time(); out=subprocess.run(['./replay'],input='\n'.join(lines)+'\n',capture_output=True,text=True).stdout.split('\n'); ms=1e3*(time.time()-t0)/len(lines)

# 급행을 지날 때마다: AMCL이 본 자리, 벽으로 잰 실제 자리, 새 기능이 냈을 고침(경로 y 0.882 기준)
rows=[]
for (s,a0),o in zip(keep,out):
    v=o.split()
    if not(.70<a0[0]<1.62 and .78<a0[1]<1.0): continue
    if len(v)>2:
        ang=float(v[1]);off=float(v[2]); yaw_true=w(math.pi-ang)
        y_true=.8895+off
        rows.append((s[0],a0[0],a0[1],y_true,math.degrees(w(a0[2]-math.pi)),math.degrees(w(yaw_true-math.pi))))
    else: rows.append((s[0],a0[0],a0[1],None,math.degrees(w(a0[2]-math.pi)),None))
p=[];last=None
for r in rows:
    if last is None or r[0]-last>3: p.append([])
    p[-1].append(r); last=r[0]
for i,q in enumerate(p):
    if len(q)<20: continue
    g=[r for r in q if r[3] is not None and abs(r[5])<25]
    if not g: continue
    e=[100*(r[3]-r[2]) for r in g]; h=[w(math.radians(r[5]-r[4]))*57.3 for r in g]
    print(f"{name} 지남 {i+1} ({time.strftime('%H:%M:%S',time.localtime(q[0][0]))}, {q[-1][0]-q[0][0]:.0f}초) 잰 비율 {len(g)}/{len(q)} | 실제-AMCL 옆 {min(e):+.1f}~{max(e):+.1f} cm, 방향 {min(h):+.1f}~{max(h):+.1f}도 | 실제 y 최소 {min(r[3] for r in g):.3f}")
    if os.environ.get('V'):
        n=-9
        for r in q:
            if r[0]-n<.5: continue
            n=r[0]; print('   %s x %.2f AMCL y %.3f 실제 y %s 방향 AMCL %+.1f 실제 %s'%(time.strftime('%H:%M:%S',time.localtime(r[0])),r[1],r[2],'%.3f'%r[3] if r[3] else '-',r[4],'%+.1f'%r[5] if r[5] is not None else '-'))
