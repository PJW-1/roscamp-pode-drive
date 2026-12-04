"""AMCL 갱신 끝(amcl_pose 수신)과 겹친 호출 대 겹치지 않은 호출의 compute_ms. 인자: 판 이름들.
  source /opt/ros/jazzy/setup.bash; python3 amcl_overlap.py [인자]
bag: /home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags (환경 변수 G_FIRST_BAGS로 바꾼다). 시각은 bag 수신 시각이다.
"""
import os
from pathlib import Path as _P
_HERE = _P(__file__).resolve().parent
import sys, bisect, statistics
sys.path.insert(0,str(_HERE.parents[2]/'2026-12-02'/'mppi_pi4_real'/'analysis'))
from bagio import read_path
from pathlib import Path
P=Path(os.environ.get('G_FIRST_BAGS','/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags'))
A=[];B=[];rate=[]
for tag in sys.argv[1:]:
    b=read_path(P/tag,{'/pode2/FollowPathMPPI_G/compute_ms','/pode2/amcl_pose','/pode2/odom'})
    c=[(t,m.data) for t,m in b['/pode2/FollowPathMPPI_G/compute_ms']]; at=[t for t,_ in b['/pode2/amcl_pose']]
    od=[(t,abs(m.twist.twist.angular.z)) for t,m in b['/pode2/odom']]; ot=[x[0] for x in od]
    for t,v in c:
        ts=t-v/1000.0
        j=bisect.bisect_left(at,ts)
        hit = j<len(at) and at[j]<=t+0.03     # 호출 중이거나 끝난 뒤 30 ms 안에 AMCL 갱신이 끝남
        (A if hit else B).append(v)
        w=od[min(bisect.bisect_left(ot,ts),len(od)-1)][1]
        n=bisect.bisect_right(at,ts)-bisect.bisect_left(at,ts-1.0)
        rate.append((w,n))
def s(x): x=sorted(x); return 'n %d p50 %.1f p90 %.1f 25초과 %d (%.1f %%) 40초과 %d'%(len(x),statistics.median(x),x[int(0.9*(len(x)-1))],sum(y>25 for y in x),100*sum(y>25 for y in x)/len(x),sum(y>40 for y in x))
print('AMCL 갱신 끝과 겹친 호출:',s(A)); print('겹치지 않은 호출:      ',s(B))
for lo,hi in ((0,0.3),(0.3,0.7),(0.7,2)):
    k=[n for w,n in rate if lo<=w<hi]
    print('  |odom w| %.1f~%.1f: 호출 %d | 직전 1 s의 amcl_pose 수 p50 %s'%(lo,hi,len(k),statistics.median(k) if k else '-'))
