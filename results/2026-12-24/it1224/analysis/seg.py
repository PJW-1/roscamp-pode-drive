"""막힌 구간 분석: 위치 오차(라이다를 지도에 다시 맞춤), 받은 길과의 어긋남, 명령, 지도에 없는 물체. seg.py <로봇> <TAG> <시작> <끝> [표시 간격]"""
import sys,glob,re,math,time,numpy as np,cv2
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions,StorageFilter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
me,tag=sys.argv[1:3]; day="2026-12-24 "; ts=lambda s:time.mktime(time.strptime(day+s,"%Y-%m-%d %H:%M:%S")); A,B=ts(sys.argv[3]),ts(sys.argv[4]); step=float(sys.argv[5]) if len(sys.argv)>5 else 1.
M="/home/ane/ros2camp/wt/team-it-1224/tools/real_pode/maps/arena_v7_fine"; y=open(M+".yaml").read(); res=float(re.search(r"resolution:\s*([\d.]+)",y)[1]); org=[float(v) for v in re.search(r"origin:\s*\[([^\]]+)\]",y)[1].split(",")]
g=cv2.imread(M+".pgm",0)[::-1]; pad=60; g=cv2.copyMakeBorder(g,pad,pad,pad,pad,cv2.BORDER_CONSTANT,value=254); D=cv2.distanceTransform((g>=90).astype(np.uint8),cv2.DIST_L2,5)*res; ox,oy=org[0]-pad*res,org[1]-pad*res; Hh,W=D.shape
def look(x,y): return D[((y-oy)/res).astype(int).clip(0,Hh-1),((x-ox)/res).astype(int).clip(0,W-1)]
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2))
S=[];mo=[];ob=[];C=[];PL=[];mount=None
for u in sorted(glob.glob(f"/home/ane/ros2camp/it_1224/bags/{me}/{tag}/*.mcap"),key=lambda x:int(re.findall(r"_(\d+)\.mcap",x)[0])):
    r=SequentialReader(); r.open(StorageOptions(uri=u,storage_id="mcap"),ConverterOptions("cdr","cdr")); ty={t.name:t.type for t in r.get_all_topics_and_types()}
    r.set_filter(StorageFilter(topics=[f"/{me}/{k}" for k in("scan","tf","tf_static","cmd_vel","plan")])); first=True
    while r.has_next():
        n,d,t=r.read_next(); t/=1e9
        if first:
            first=False
            if t<A-4: r.seek(int((A-4)*1e9)); 
        if t>B+1: break
        if t<A-4 and not n.endswith("static"): continue
        m=deserialize_message(d,get_message(ty[n])); k=n.split("/")[-1]; st=lambda h:h.stamp.sec+h.stamp.nanosec*1e-9
        if k in("tf","tf_static"):
            for f in m.transforms:
                v=(st(f.header),f.transform.translation.x,f.transform.translation.y,yaw(f.transform.rotation)); c=f.child_frame_id
                if c.endswith("odom"): mo.append(v)
                elif c.endswith("base_footprint"): ob.append(v)
        elif k=="scan": S.append((st(m.header),m))
        elif k=="cmd_vel": C.append((t,m.linear.x,m.angular.z))
        elif k=="plan": PL.append((t,np.array([(p.pose.position.x,p.pose.position.y) for p in m.poses])))
mo=np.array(sorted(mo));ob=np.array(sorted(ob));C=np.array(C); ob[:,3]=np.unwrap(ob[:,3]); mo[:,3]=np.unwrap(mo[:,3])
def pose(t):
    o=[np.interp(t,ob[:,0],ob[:,k]) for k in(1,2,3)]; i=max(0,np.searchsorted(mo[:,0],t+1e-6)-1); m=mo[min(i,len(mo)-1)]; c,s=math.cos(m[3]),math.sin(m[3])
    return m[1]+c*o[0]-s*o[1],m[2]+s*o[0]+c*o[1],o[2]+m[3]
def fit(P,ax,ay,at,q,an):
    best=(9,0,0,0)
    for rng,ds,da in((.06,.02,2.),(.02,.005,.5)):
        b0=best; n=int(round(rng/ds)); aa=np.arange(-8,8.1,da) if rng>.03 else np.arange(-2,2.1,da)
        for a in aa+(0 if rng>.03 else b0[3]):
            X=ax+q*np.cos(an+at+math.radians(a)); Y=ay+q*np.sin(an+at+math.radians(a))
            for i in range(-n,n+1):
                for j in range(-n,n+1):
                    dx,dy=i*ds+(0 if rng>.03 else b0[1]),j*ds+(0 if rng>.03 else b0[2]); e=np.minimum(look(X+dx,Y+dy),.05).mean()+1e-4*(abs(dx)+abs(dy))*10
                    if e<best[0]: best=(e,dx,dy,a)
    return best
print(f"== {me} {tag} {sys.argv[3]}~{sys.argv[4]}"); last=0; E=[]
for t,l in S:
    if not A<=t<=B or t-last<step: continue
    last=t; x,yy,th=pose(t); w=(pose(t+.15)[2]-pose(t-.15)[2])/.3; q=np.array(l.ranges); k=np.isfinite(q)&(q>.10)&(q<2.3); an=(l.angle_min+np.arange(len(q))*l.angle_increment+math.pi)[k]; q=q[k]; stp=max(1,len(q)//160)
    e=fit(None,x,yy,th,q[::stp],an[::stp]); X=x+e[1]+q*np.cos(an+th+math.radians(e[3])); Y=yy+e[2]+q*np.sin(an+th+math.radians(e[3])); off=look(X,Y)>.05
    P=[p for tt,p in PL if tt<=t and len(p)]; err=dh=float("nan")
    if P:
        d=np.hypot(P[-1][:,0]-x,P[-1][:,1]-yy); i=int(d.argmin()); j=min(len(P[-1])-1,i+15); err=d[i]*100; v=P[-1][j]-P[-1][i]; dh=(math.degrees(math.atan2(v[1],v[0])-th)+180)%360-180 if np.hypot(*v)>.02 else float("nan")
    ci=np.searchsorted(C[:,0],t); c=C[min(ci,len(C)-1)] if len(C) else (0,0,0)
    near=sorted({(round(a/.05)*.05,round(b/.05)*.05) for a,b in zip(X[off],Y[off]) if math.hypot(a-x,b-yy)<.3}); E.append((e[1],e[2],e[3],w))
    print(time.strftime("%T",time.localtime(t))+".%d"%(t%1*10),"(%.2f,%.2f) %4.0f도 돎 %+.2f | 위치 오차 %+3.0f %+3.0f mm %+4.1f도 (맞음 %.0f mm) | 길에서 %.0f cm, 길과 방향차 %+4.0f도 | 명령 %.2f %+.2f | 30cm 안 물체 %s"%(x,yy,(math.degrees(th)+180)%360-180,w,e[1]*1000,e[2]*1000,e[3],e[0]*1000,err,dh,c[1],c[2]," ".join("%.2f,%.2f"%p for p in near[:7])))
if E: E=np.array(E); print("  위치 오차 크기 중간 %.0f mm 최대 %.0f mm, 각도 중간 %.1f도 최대 %.1f도 (%d장)"%(np.median(np.hypot(E[:,0],E[:,1]))*1000,np.hypot(E[:,0],E[:,1]).max()*1000,np.median(abs(E[:,2])),abs(E[:,2]).max(),len(E)))
