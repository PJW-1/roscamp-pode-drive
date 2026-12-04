"""호출 끝 시각의 local costmap 발행 주기(0.2 s) 안 위상별 compute_ms. 인자: 판 이름들.
  source /opt/ros/jazzy/setup.bash; python3 costmap_phase.py [인자]
bag: /home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags (환경 변수 G_FIRST_BAGS로 바꾼다). 시각은 bag 수신 시각이다.
"""
import os
from pathlib import Path as _P
_HERE = _P(__file__).resolve().parent
import sys, bisect, statistics, collections
sys.path.insert(0,str(_HERE.parents[2]/'2026-12-02'/'mppi_pi4_real'/'analysis'))
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float32
from pathlib import Path
P=Path(os.environ.get('G_FIRST_BAGS','/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags'))
def read(tag):
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(P/tag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    c=[]; cm=[]
    while r.has_next():
        tp,d,ts=r.read_next()
        if tp=='/pode2/FollowPathMPPI_G/compute_ms': c.append((ts*1e-9,deserialize_message(d,Float32).data))
        elif tp=='/pode2/local_costmap/costmap': cm.append(ts*1e-9)
    return c,cm
tot=collections.Counter(); hv=collections.Counter(); ex=collections.defaultdict(list)
for tag in sys.argv[1:]:
    c,cm=read(tag)
    gaps=[b-a for a,b in zip(cm,cm[1:])]
    print(tag,'costmap msgs',len(cm),'gap p50 %.3f min %.3f max %.3f'%(statistics.median(gaps),min(gaps),max(gaps)))
    for t,v in c:
        j=bisect.bisect_right(cm,t)-1
        if j<0 or t-cm[j]>0.6: continue
        ph=(t-cm[j])%0.2
        b=int(ph/0.025)
        tot[b]+=1; ex[b].append(v)
        if v>25: hv[b]+=1
print('위상(호출 끝 − 최근 costmap 발행) mod 0.2 s, 25 ms 칸')
for b in range(8):
    x=sorted(ex[b]); 
    print('  %.3f~%.3f: 호출 %4d | p50 %.1f p90 %.1f | 25 ms 초과 %3d (%.1f %%)'%(b*0.025,(b+1)*0.025,tot[b],statistics.median(x),x[int(0.9*(len(x)-1))],hv[b],100*hv[b]/tot[b]))
