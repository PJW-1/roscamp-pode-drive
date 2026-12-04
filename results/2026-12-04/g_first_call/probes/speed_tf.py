"""호출 시점의 속도 구간별 compute_ms와 TF 여유(map→odom 스탬프 − odom→base 스탬프). 실물 다섯 bag과 시뮬 G_oe3.
  source /opt/ros/jazzy/setup.bash; python3 speed_tf.py [인자]
bag: /home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags (환경 변수 G_FIRST_BAGS로 바꾼다). 시각은 bag 수신 시각이다.
"""
import os
from pathlib import Path as _P
_HERE = _P(__file__).resolve().parent
import sys, bisect, statistics
sys.path.insert(0,str(_HERE.parents[2]/'2026-12-02'/'mppi_pi4_real'/'analysis'))
from bagio import read_path, topics_of
from pathlib import Path
import collections
def run(path, ns, ctl, label):
    have=topics_of(path)
    C=f'{ns}/{ctl}/compute_ms'
    b=read_path(path,{C,f'{ns}/odom',f'{ns}/tf'}&have)
    c=[(t,m.data) for t,m in b[C]]
    od=[(t,m.twist.twist.linear.x,m.twist.twist.angular.z) for t,m in b[f'{ns}/odom']]; ot=[o[0] for o in od]
    mo=[]; ob=[]
    for t,m in b[f'{ns}/tf']:
        for tr in m.transforms:
            st=tr.header.stamp.sec+tr.header.stamp.nanosec*1e-9
            if tr.header.frame_id.endswith('map') and tr.child_frame_id.endswith('odom'): mo.append((t,st))
            elif tr.header.frame_id.endswith('odom') and tr.child_frame_id.endswith('base_footprint'): ob.append((t,st))
    mot=[x[0] for x in mo]; obt=[x[0] for x in ob]
    bins=collections.defaultdict(list); rows=[]
    ct=[x[0] for x in c]
    k0=0
    for i,(t,v) in enumerate(c):
        if i==0 or t-ct[i-1]>0.15: k0=i
        ts=t-v/1000.0
        o=od[min(bisect.bisect_left(ot,ts),len(od)-1)]
        wb=min(int(abs(o[2])/0.25),4); vb=0 if o[1]<0.03 else 1
        bins[(vb,wb)].append(v)
        # TF 여유: 호출 시작 때 받은 최신 map→odom 스탬프 − 최신 odom→base 스탬프
        a=bisect.bisect_right(mot,ts)-1; q=bisect.bisect_right(obt,ts)-1
        lead=None
        if a>=0 and q>=0:
            smax=max(s for _,s in mo[max(0,a-5):a+1])
            lead=smax-ob[q][1]
        rows.append((i-k0+1,v,lead,ts-mot[a] if a>=0 else None))
    print('==',label,'calls',len(c),'map->odom msgs',len(mo),'odom->base msgs',len(ob))
    for vb in (0,1):
        for wb in range(5):
            x=sorted(bins.get((vb,wb),[]))
            if x: print('  v%s |w| %.2f~%s: n %4d p50 %.1f p90 %.1f max %.1f over25 %d'%('<0.03' if vb==0 else '>=0.03',wb*0.25,'%.2f'%((wb+1)*0.25) if wb<4 else '',len(x),statistics.median(x),x[int(0.9*(len(x)-1))],x[-1],sum(y>25 for y in x)))
    leads=[r[2] for r in rows if r[2] is not None]
    if leads:
        s=sorted(leads); print('  TF 여유(map->odom 스탬프 − odom->base 스탬프) s: min %.3f p05 %.3f p50 %.3f | 0 미만 %d'%(s[0],s[int(0.05*(len(s)-1))],statistics.median(s),sum(x<0 for x in s)))
        big=[r for r in rows if r[1]>25]
        if big: print('  25 ms 넘은 호출 %d개의 TF 여유 min %.3f p50 %.3f ; map->odom 마지막 수신 뒤 경과 p50 %.3f max %.3f (전체 p50 %.3f)'%(len(big),min(r[2] for r in big),statistics.median(r[2] for r in big),statistics.median(r[3] for r in big),max(r[3] for r in big),statistics.median(r[3] for r in rows)))
P=Path(os.environ.get('G_FIRST_BAGS','/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags'))
for tag in ['1204_mux1','1204_mux2b','1204_trim1b','1203_g','1203_g_order3']:
    run(P/tag,'/pode2','FollowPathMPPI_G',tag)
run(Path('/home/ane/ros2camp/podedrive_ws/mppi_0b6_2026-12-03/sim/G_oe3/oe3/bag'),'/pode1','FollowPathMPPI_G','sim_G_oe3')
