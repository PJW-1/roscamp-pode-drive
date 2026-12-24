"""길 요청 때마다 로봇이 방금 따라가던 길에서 얼마나 떨어져 있었나. offdist.py <이름> <mcap 폴더> <로봇>"""
import sys,glob,re,math,json,numpy as np
sys.path.insert(0,"/home/ane/ros2camp/wt/team-it-1224/pode/pode_plan_keep")
from pode_plan_keep import route as K
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions,StorageFilter
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Path
nm,d,me=sys.argv[1:4]; E=[]
for u in sorted(glob.glob(d+"/*.mcap"),key=lambda x:int((re.findall(r"_(\d+)\.mcap",x) or [0])[0])):
    r=SequentialReader(); r.open(StorageOptions(uri=u,storage_id="mcap"),ConverterOptions("cdr","cdr")); r.set_filter(StorageFilter(topics=[f"/{me}/plan",f"/{me}/plan_kept"]))
    while r.has_next():
        n,b,t=r.read_next(); m=deserialize_message(b,Path); p=[(q.pose.position.x,q.pose.position.y) for q in m.poses]
        if p: E.append((t/1e9,n.endswith("kept"),p))
E.sort(key=lambda e:e[0]); out=[]; prev=None; pt=0; new=None
for t,k,p in E:
    if not k: new=(t,p); continue
    if new and prev and t-pt<4 and math.dist(prev[-1],p[-1])<.05 and t-new[0]<.5:
        s=K._nearest(prev,new[1][0]); rest=prev[s:]
        if len(rest)>1:
            same=max(K.distance_to(p,q) for q in new[1])<.03; out.append((K.distance_to(rest,new[1][0]),0 if same else 1,t,K.length(rest),K.length(new[1])))
    prev,pt=p,t
json.dump(out,open(f"/home/ane/ros2camp/it_1224/analysis/off_{nm}.json","w"))
