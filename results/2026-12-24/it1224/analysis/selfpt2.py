"""로봇 몸 가까이(중심 16 cm 안)에서 늘 같은 방향 · 거리로 잡히는 라이다 점 = 로봇 자신이나 달린 물건. selfpt.py <로봇> <mcap 폴더> [이름]"""
import sys,glob,re,math,time,numpy as np,cv2
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions,StorageFilter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
me,d=sys.argv[1:3]; nm=sys.argv[3] if len(sys.argv)>3 else d.rstrip("/").split("/")[-1]
FP=np.array(eval(re.search(r'footprint: "(\[\[0\.040.*?\]\])"',open("/home/ane/ros2camp/it_1224/analysis/nav2_params_pode1.yaml").read())[1]),np.float32)
V=None; mv=[]; rows=[]; T0=None
for u in sorted(glob.glob(d+"/*.mcap"),key=lambda x:int(re.findall(r"_(\d+)\.mcap",x)[0])):
    r=SequentialReader(); r.open(StorageOptions(uri=u,storage_id="mcap"),ConverterOptions("cdr","cdr")); ty={t.name:t.type for t in r.get_all_topics_and_types()}
    r.set_filter(StorageFilter(topics=[f"/{me}/scan",f"/{me}/odom"])); v=0; k=0
    while r.has_next():
        n,b,t=r.read_next()
        if n.endswith("odom"):
            k+=1
            if k%6==0: m=deserialize_message(b,get_message(ty[n])); v=abs(m.twist.twist.linear.x)
            continue
        if v<.05: continue
        m=deserialize_message(b,get_message(ty[n])); q=np.array(m.ranges); an=m.angle_min+np.arange(len(q))*m.angle_increment+math.pi; ok=np.isfinite(q)&(q>=m.range_min)&(q<.13); x,y=q[ok]*np.cos(an[ok])-.017,q[ok]*np.sin(an[ok])
        dist=np.array([-cv2.pointPolygonTest(FP.reshape(-1,1,2),(float(a),float(c)),True) for a,c in zip(x,y)]) if ok.any() else np.zeros(0)
        rows.append((t/1e9,[(round(math.degrees(math.atan2(c,a+.017))/5)*5,math.hypot(a+.017,c),e) for a,c,e in zip(x,y,dist)]))
N=len(rows); print(f"== {me} {nm}: 달리는 동안 스캔 {N}장")
Q={}
for t,L in rows:
    for sg in(-1,1):
        z=[(q,e,b) for b,q,e in L if 130<=sg*b<=170 and .04<=q<=.09]
        if z: Q.setdefault(sg,[]).append(max(z,key=lambda v:v[1]))
for sg in Q:
    z=np.array(Q[sg]); print("   %s 기둥 자리: 있는 스캔 %.0f%%, 가장 바깥 점이 몸 밖으로 중간 %+.2f cm (5~95%% %+.2f~%+.2f), 몸 밖(0 초과) %.0f%%, 1.25 cm 초과 %.0f%%"%("오른쪽 뒤" if sg<0 else "왼쪽 뒤  ",100*len(z)/N,np.median(z[:,1])*100,*np.percentile(z[:,1],[5,95])*100,100*(z[:,1]>0).mean(),100*(z[:,1]>.0125).mean()))
