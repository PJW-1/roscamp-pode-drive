"""길 유지 노드가 준 길(plan_kept)이 로봇에서 곧게 갈 수 없는(사이에 벽 · 진열대) 옛 길이었던 때를 센다. keepcheck.py <로봇> <TAG>"""
import sys,glob,re,math,time,bisect,yaml,numpy as np,cv2
sys.path.insert(0,"/home/ane/ros2camp/wt/team-it-1224/pode/pode_plan_keep")
from pode_plan_keep import route as K
from rosbag2_py import SequentialReader,StorageOptions,ConverterOptions,StorageFilter
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Path
me,tag=sys.argv[1:3]; MP=sys.argv[3]; y=yaml.safe_load(open(MP)); im=cv2.imread(MP.rsplit("/",1)[0]+"/"+y["image"],0); OCC=(255-im.astype(float))/255>y["occupied_thresh"]; H,Wd=OCC.shape; R=y["resolution"]; o=y["origin"]
def wall(a,b):
    n=int(math.dist(a,b)/.004)+2
    for k in np.linspace(0,1,n):
        c=int((a[0]+(b[0]-a[0])*k-o[0])/R); r=H-1-int((a[1]+(b[1]-a[1])*k-o[1])/R)
        if 0<=r<H and 0<=c<Wd and OCC[r,c]: return True
    return False
new,kep=[],[]
for u in sorted(glob.glob(f"../bags/{me}/{tag}/*.mcap"),key=lambda x:int(re.findall(r"_(\d+)\.mcap",x)[0])):
    r=SequentialReader(); r.open(StorageOptions(uri=u,storage_id="mcap"),ConverterOptions("cdr","cdr")); r.set_filter(StorageFilter(topics=[f"/{me}/plan",f"/{me}/plan_kept"]))
    while r.has_next():
        n,d,t=r.read_next(); m=deserialize_message(d,Path); p=[(q.pose.position.x,q.pose.position.y) for q in m.poses]
        if p: (kep if n.endswith("kept") else new).append((t/1e9,p))
tk=[t for t,_ in kep]; tot=kept=bad=0; ev=[]; B=[]
for t,p in new:
    i=bisect.bisect_left(tk,t-.02)
    if i>=len(kep) or kep[i][0]-t>.5: continue
    g=kep[i][1]; tot+=1
    if max(K.distance_to(g,q) for q in p)<.03: continue      # 새 길을 그대로 줌
    kept+=1; d=K.distance_to(g,p[0]); near=min(g,key=lambda q:math.dist(q,p[0])); w=wall(p[0],near)
    bad+=w; ev.append((t,p[0],d,K.length(g),K.length(p),w))
print(f"== {me} {tag}: 길 요청 {tot}번, 옛 길을 준 때 {kept}번, 그중 사이에 벽 · 진열대가 있는 때 {bad}번")
last=0
for t,a,d,lg,ln,w in ev:
    print("   %s 로봇(%.2f,%.2f) 옛 길까지 %.1f cm, 남은 옛 길 %.2f m, 새 길 %.2f m %s"%(time.strftime("%T",time.localtime(t)),*a,d*100,lg,ln,"사이에 벽 · 진열대" if w else ""))
