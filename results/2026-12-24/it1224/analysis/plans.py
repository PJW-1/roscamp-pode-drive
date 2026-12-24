"""새로 그린 길(plan)과 제어기가 받은 길(plan_kept)을 나란히 적는다. plans.py <로봇> <TAG> <시작> <끝>"""
import sys,glob,re,time,math,numpy as np
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions,StorageFilter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
me,tag=sys.argv[1:3]; ts=lambda s:time.mktime(time.strptime("2026-12-24 "+s,"%Y-%m-%d %H:%M:%S")); A,B=ts(sys.argv[3]),ts(sys.argv[4]); pose=None; last={}
for u in sorted(glob.glob(f"/home/ane/ros2camp/it_1224/bags/{me}/{tag}/*.mcap"),key=lambda x:int(re.findall(r"_(\d+)\.mcap",x)[0])):
    r=SequentialReader(); r.open(StorageOptions(uri=u,storage_id="mcap"),ConverterOptions("cdr","cdr")); ty={t.name:t.type for t in r.get_all_topics_and_types()}
    r.set_filter(StorageFilter(topics=[f"/{me}/{k}" for k in("plan","plan_kept","amcl_pose")]))
    r.seek(int(A*1e9))
    while r.has_next():
        n,d,t=r.read_next(); t/=1e9
        if t<A: continue
        if t>B: break
        m=deserialize_message(d,get_message(ty[n])); k=n.split("/")[-1]
        if k=="amcl_pose": pose=(m.pose.pose.position.x,m.pose.pose.position.y); continue
        P=np.array([(p.pose.position.x,p.pose.position.y) for p in m.poses]) if m.poses else np.zeros((0,2))
        dd="-" if pose is None or not len(P) else "%.0f cm"%(np.hypot(P[:,0]-pose[0],P[:,1]-pose[1]).min()*100)
        L=np.hypot(*np.diff(P,axis=0).T).sum() if len(P)>1 else 0
        print("%s.%d %-9s 로봇 %s 길까지 %-6s 길이 %.2f m n=%d "%(time.strftime("%T",time.localtime(t)),t%1*10,k,"(%.2f,%.2f)"%pose if pose else "-",dd,L,len(P))," ".join("%.2f,%.2f"%tuple(p) for p in P[::max(1,len(P)//10)]))
