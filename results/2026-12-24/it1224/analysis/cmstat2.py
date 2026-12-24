"""로봇의 가까운 장애물 지도(1.25 cm, odom 틀)를 스캔으로 다시 만들고 몸이 닿는 것으로 나오는지 본다. cm.py <로봇> <TAG> <시작> <끝> [간격]"""
import sys,glob,re,math,time,os,numpy as np,cv2
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions,StorageFilter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
me,tag=sys.argv[1:3]; day=os.environ.get("DAY","2026-12-24")+" "; ts=lambda s:time.mktime(time.strptime(day+s,"%Y-%m-%d %H:%M:%S")); A,B=ts(sys.argv[3]),ts(sys.argv[4]); step=float(sys.argv[5]) if len(sys.argv)>5 else .5
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2)); S=[];mo=[];ob=[];C=[]
for u in sorted(glob.glob((os.environ.get("BAG") or f"/home/ane/ros2camp/it_1224/bags/{me}/{tag}")+"/*.mcap"),key=lambda x:int(re.findall(r"_(\d+)\.mcap",x)[0])):
    r=SequentialReader(); r.open(StorageOptions(uri=u,storage_id="mcap"),ConverterOptions("cdr","cdr")); ty={t.name:t.type for t in r.get_all_topics_and_types()}
    r.set_filter(StorageFilter(topics=[f"/{me}/{k}" for k in("scan","tf","cmd_vel")])); r.seek(int((A-9)*1e9))
    while r.has_next():
        n,d,t=r.read_next(); t/=1e9
        if t>B+1: break
        if t<A-9: continue
        m=deserialize_message(d,get_message(ty[n])); st=lambda h:h.stamp.sec+h.stamp.nanosec*1e-9
        if n.endswith("tf"):
            for f in m.transforms:
                v=(st(f.header),f.transform.translation.x,f.transform.translation.y,yaw(f.transform.rotation))
                if f.child_frame_id.endswith("odom"): mo.append(v)
                elif f.child_frame_id.endswith("base_footprint"): ob.append(v)
        elif n.endswith("scan"): S.append((st(m.header),m))
        else: C.append((t,m.linear.x,m.angular.z))
mo=np.array(sorted(mo));ob=np.array(sorted(ob));C=np.array(C); ob[:,3]=np.unwrap(ob[:,3])
P=lambda t:[np.interp(t,ob[:,0],ob[:,k]) for k in(1,2,3)]
R=.0125; x0,y0,_=P(A); N=480; ox,oy=x0-N*R/2,y0-N*R/2; G=np.zeros((N,N),np.uint8)
FP=np.array(eval(re.search(r'footprint: "(\[\[0\.040.*?\]\])"',open("/home/ane/ros2camp/it_1224/analysis/nav2_params_pode1.yaml").read())[1])); print("몸 점",len(FP),"가장 먼 점 %.3f"%np.hypot(*FP.T).max())
def outline(x,y,th):
    c,s=math.cos(th),math.sin(th); Q=np.c_[x+c*FP[:,0]-s*FP[:,1],y+s*FP[:,0]+c*FP[:,1]]; I=[]
    for a,b in zip(Q,np.roll(Q,-1,0)):
        k=np.linspace(0,1,12)[:,None]; I.append(a+(b-a)*k)
    return np.unique(np.floor((np.concatenate(I)-[ox,oy])/R).astype(int),axis=0)
def hit(x,y,th): q=outline(x,y,th); return q[G[q[:,1],q[:,0]]>0]
def mp(cells,t):
    m=mo[max(0,np.searchsorted(mo[:,0],t+1e-6)-1)]; w=(cells+.5)*R+[ox,oy]; c,s=math.cos(m[3]),math.sin(m[3]); return np.c_[m[1]+c*w[:,0]-s*w[:,1],m[2]+s*w[:,0]+c*w[:,1]]
print(f"== {me} {tag} {sys.argv[3]}~{sys.argv[4]}"); up=out=0; REC=[]
for t,l in S:
    if t-up<.19: continue
    up=t; x,y,th=P(t); sx,sy=x-.017*math.cos(th),y-.017*math.sin(th); q=np.array(l.ranges); an=l.angle_min+np.arange(len(q))*l.angle_increment+math.pi+th; ok=np.isfinite(q)&(q>=l.range_min)&(q<=l.range_max)
    if os.environ.get('MASK')=='1': rb=np.degrees(np.abs((an-th+math.pi)%(2*math.pi)-math.pi)); ok&=~((rb>=130)&(rb<=170)&(q>=.04)&(q<=.09))
    q,an=q[ok],an[ok]; d=np.arange(0,3,R*.6); L=np.minimum(q,3)[:,None]-R; m=d[None]<L; X=sx+d[None]*np.cos(an)[:,None]; Y=sy+d[None]*np.sin(an)[:,None]
    i=((X-ox)/R).astype(int).clip(0,N-1); j=((Y-oy)/R).astype(int).clip(0,N-1); G[j[m],i[m]]=0
    k=q<2.5; G[((sy+q[k]*np.sin(an[k])-oy)/R).astype(int).clip(0,N-1),((sx+q[k]*np.cos(an[k])-ox)/R).astype(int).clip(0,N-1)]=1
    fc=np.unique(np.floor((np.c_[x,y]-[ox,oy])/R).astype(int),axis=0)  # 몸 안 지우기(footprint_clearing)
    cv=np.zeros_like(G); c,s=math.cos(th),math.sin(th); poly=((np.c_[x+c*FP[:,0]-s*FP[:,1],y+s*FP[:,0]+c*FP[:,1]]-[ox,oy])/R).astype(np.int32); cv2.fillPoly(cv,[poly],1); 
    if os.environ.get("CLR","1")=="1": G[cv>0]=0
    if not A<=t<=B: continue
    n2=t+.1; x,y,th=P(n2); i=np.searchsorted(ob[:,0],n2); v=math.hypot(*(np.array(P(n2+.15)[:2])-P(n2-.15)[:2]))/.3; w=abs(P(n2+.15)[2]-P(n2-.15)[2])/.3
    h=len(hit(x,y,th))>0; r1=any(len(hit(x,y,th+sg*a)) for sg in(-1,1) for a in(.1,.2)); r2=len(hit(x-.02*math.cos(th),y-.02*math.sin(th),th))>0
    REC.append((t,h,r1,r2,v>.03 or w>.1))

import json
Z=np.array(REC,float); m=Z[:,4]>0; lab="기둥 뺌  " if os.environ.get("MASK")=="1" else "그대로  "
f=lambda z,k: 100*z[:,k].mean() if len(z) else float("nan")
print("RES %s %-8s %s~%s %s 움직일 때(%d회): 몸이 닿은 것으로 %.0f%%, 조금만 돌아도 닿음 %.0f%%, 2 cm 후진하면 닿음 %.0f%%"%(me,tag,sys.argv[3],sys.argv[4],lab,m.sum(),f(Z[m],1),f(Z[m],2),f(Z[m],3)))
lf=os.environ.get("LOG")
if lf:
    F=np.array([float(x) for x in re.findall(r"\[(179\d{7}\.\d+)\][^\n]*Optimizer fail",open(lf,errors="ignore").read())]); F=F[(F>=A)&(F<=B)]
    if len(F):
        k=np.array([Z[abs(Z[:,0]-x).argmin(),1] for x in F]); sec=np.unique(F.astype(int)); print("RES    제어기 계산 실패 %d번(%d초) 가운데 내 재현에서도 몸이 닿은 때 %.0f%%"%(len(F),len(sec),100*k.mean()))
