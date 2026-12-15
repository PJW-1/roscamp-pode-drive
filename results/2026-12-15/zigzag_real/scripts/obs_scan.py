"""bag 라이다 점으로 통로 안 실제 장애물 자리와, 판정 다리 동안 몸 윤곽 ↔ 라이다 점 최소 거리를 잰다(12-15 분석용).
  cd results/2026-12-15/zigzag_real && python3 scripts/obs_scan.py > out/obs_scan.txt
scan 틀 rplidar_link는 base_link에서 x −0.017 m, yaw 180°(bag tf_static)."""
import sys,math,csv,bisect,shutil
sys.path.insert(0,'../rotation'); sys.path.insert(0,'.')
import rot_judge as rj, zz_judge as z, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
uri,tmp=rj._unzip('robot/1215_zz2')
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=uri,storage_id='mcap'),rosbag2_py.ConverterOptions('cdr','cdr'))
types={t.name:t.type for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=['/pode2/scan']))
scans=[]
while r.has_next():
    tp,data,t=r.read_next(); scans.append((t/1e9,deserialize_message(data,get_message(types[tp]))))
shutil.rmtree(tmp,ignore_errors=True)
d=rj.load_bag('robot/1215_zz2'); P=d['pose']; PT=[p[0] for p in P]
off=z.offsets('runs/run_1215_zz2.log')
LX,LTH=-0.017,math.pi
def pts_at(t):
    i=bisect.bisect_left([s[0] for s in scans],t); ts,m=scans[min(i,len(scans)-1)]
    j=bisect.bisect_left(PT,ts); _,x,y,th=P[min(j,len(P)-1)]
    ox,oy=x+math.cos(th)*LX,y+math.sin(th)*LX
    return [(ox+rg*math.cos(th+LTH+m.angle_min+k*m.angle_increment),oy+rg*math.sin(th+LTH+m.angle_min+k*m.angle_increment)) for k,rg in enumerate(m.ranges) if m.range_min<rg<m.range_max],(x,y,th)
def report(tag,t):
    pts,pose=pts_at(t)
    a=[(x,y) for x,y in pts if 0.62<=x<=1.6 and 0.415<=y<=0.745]
    print(f'== {tag} pose ({pose[0]:.3f},{pose[1]:.3f},{math.degrees(pose[2]):.0f}) aisle pts {len(a)}')
    # 단순 묶음: x로 정렬해 3 cm 넘게 떨어지면 새 묶음
    a.sort(); cl=[]
    for p in a:
        if cl and min(math.hypot(p[0]-q[0],p[1]-q[1]) for q in cl[-1])<0.04: cl[-1].append(p)
        else: cl.append([p])
    for c in cl:
        if len(c)>=2: print(f'   n={len(c):3d} x {min(p[0] for p in c):.3f}-{max(p[0] for p in c):.3f}  y {min(p[1] for p in c):.3f}-{max(p[1] for p in c):.3f}')
for n,leg in ((1,'1215_zz2_r1'),(3,'1215_zz2_r3')):
    row=[r for r in csv.reader(open('runs/legs_1215_zz2.csv')) if r[0]==leg][0]
    t0=float(row[3])+off[n]
    for dt in (0.3,12.0,30.0):
        report(f'run {n} +{dt}s',t0+dt)

print('--- 몸 윤곽 ↔ 라이다 점 최소 거리(로봇 틀, 자기 몸 안 점 제외)')
for n,leg in ((1,'1215_zz2_r1'),(3,'1215_zz2_r3')):
    row=[r for r in csv.reader(open('runs/legs_1215_zz2.csv')) if r[0]==leg][0]
    t0,t1=float(row[3])+off[n],float(row[4])+off[n]
    best=(9,None)
    for ts,m in scans:
        if not t0<=ts<=t1: continue
        for k,rg in enumerate(m.ranges):
            if not m.range_min<rg<m.range_max or rg>0.4: continue
            a=LTH+m.angle_min+k*m.angle_increment
            px,py=LX+rg*math.cos(a),rg*math.sin(a)
            if z._inside((px,py),rj.FOOT): continue
            dd=min(z._seg_point((px,py),rj.FOOT[i],rj.FOOT[(i+1)%len(rj.FOOT)]) for i in range(len(rj.FOOT)))
            if dd<best[0]: best=(dd,ts-t0,px,py)
    print(f'run {n}: 최소 {best[0]*100:.1f} cm at +{best[1]:.1f}s, 로봇 틀 점 ({best[2]:.3f},{best[3]:.3f})')
