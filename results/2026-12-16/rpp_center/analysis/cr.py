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
E=[];cnt=[0,0];where={}
for (s,a0),o in zip(keep,out):
    v=o.split(); hit=len(v)>2; ex=.85<a0[0]<1.5 and .82<a0[1]<.95 and abs(a0[2])>2.8
    if hit and not (.5<a0[0]<1.75 and a0[1]>.79): where[(round(a0[0],1),round(a0[1],1))]=where.get((round(a0[0],1),round(a0[1],1)),0)+1
    if not ex: continue
    cnt[1]+=1; cnt[0]+=hit
    if not hit: continue
    a=s[1]+s[2]*np.arange(len(s[3]))+math.pi; k=np.isfinite(s[3])&(s[3]>.085)&(s[3]<2.6); P=np.c_[s[3][k]*np.cos(a[k])-.017,s[3][k]*np.sin(a[k])]
    b=min((minimize(cost,q,args=(P,),method='Nelder-Mead',options=dict(initial_simplex=[q,(q[0]+.03,q[1],q[2]),(q[0],q[1]+.02,q[2]),(q[0],q[1],q[2]+.08)],maxiter=200)) for q in [a0,(a0[0],a0[1]-.03,a0[2]),(a0[0],a0[1]-.02,a0[2]-.06),(a0[0],a0[1]-.02,a0[2]+.06)]),key=lambda r:r.fun).x
    # 서쪽을 보므로 왼쪽 = 남쪽: 가운데(y 0.8895)까지 옆 거리 offset = y - 0.8895, 각 = pi - yaw
    E.append((100*(float(v[2])-(b[1]-.8895)),math.degrees(w(float(v[1])-w(math.pi-b[2]))),float(v[3])))
E=np.array(E)
print(f'{name}: 급행 스캔 {cnt[1]}개 중 {cnt[0]}개({100*cnt[0]/max(1,cnt[1]):.0f}%)에서 선을 구함 | 옆 차이 중앙 {np.median(E[:,0]):+.2f} cm, 95% {np.percentile(abs(E[:,0]),95):.2f} | 각 차이 중앙 {np.median(E[:,1]):+.2f}도, 95% {np.percentile(abs(E[:,1]),95):.2f} | 폭 {np.median(E[:,2]):.3f} | {ms:.2f} ms/스캔 | 급행 밖에서 구함 {sum(where.values())}/{len(keep)}: {sorted(where.items(),key=lambda x:-x[1])[:6]}')
