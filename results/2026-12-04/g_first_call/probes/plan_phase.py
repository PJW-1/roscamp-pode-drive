"""경로(/plan) 도착 시각 기준 50 ms 칸별 compute_ms(넘겨받음 직후 10개 호출은 뺀다).
  source /opt/ros/jazzy/setup.bash; python3 plan_phase.py [인자]
bag: /home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags (환경 변수 G_FIRST_BAGS로 바꾼다). 시각은 bag 수신 시각이다.
"""
import os
from pathlib import Path as _P
_HERE = _P(__file__).resolve().parent
import sys, bisect, statistics, collections
sys.path.insert(0,str(_HERE.parents[2]/'2026-12-02'/'mppi_pi4_real'/'analysis'))
from bagio import read_path
from pathlib import Path
P=Path(os.environ.get('G_FIRST_BAGS','/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags'))
def run(tags, ns, ctl, base, label):
    after=collections.defaultdict(list); before=collections.defaultdict(list); order=collections.defaultdict(list)
    for tag in tags:
        b=read_path(base/tag,{f'{ns}/{ctl}/compute_ms',f'{ns}/plan'})
        c=[(t,m.data) for t,m in b[f'{ns}/{ctl}/compute_ms']]; pt=[t for t,_ in b[f'{ns}/plan']]
        ct=[x[0] for x in c]
        seen=collections.Counter()
        for i,(t,v) in enumerate(c):
            if i==0 or t-ct[i-1]>0.15: k0=i
            if i-k0<10: continue          # 넘겨받음 직후 10개는 뺀다(따로 본다)
            ts=t-v/1000.0
            j=bisect.bisect_right(pt,ts)-1
            if j>=0 and ts-pt[j]<1.3:
                after[min(int((ts-pt[j])/0.05),23)].append(v)
                seen[j]+=1; 
                if seen[j]<=6: order[seen[j]].append(v)
            jn=bisect.bisect_left(pt,ts)
            if jn<len(pt) and pt[jn]-ts<0.5: before[int((pt[jn]-ts)/0.05)].append(v)
    print('==',label)
    print('  경로 도착 뒤 n번째로 시작한 호출:', ' | '.join('%d번째 n %d p50 %.1f p90 %.1f 25초과 %d'%(k,len(v),statistics.median(v),sorted(v)[int(0.9*(len(v)-1))],sum(x>25 for x in v)) for k,v in sorted(order.items())))
    print('  호출 시작 − 직전 경로 도착 (50 ms 칸):')
    for bb in sorted(after):
        x=sorted(after[bb]); print('    +%.2f~: n %3d p50 %5.1f p90 %5.1f 25초과 %2d (%.0f %%)'%(bb*0.05,len(x),statistics.median(x),x[int(0.9*(len(x)-1))],sum(y>25 for y in x),100*sum(y>25 for y in x)/len(x)))
    print('  다음 경로 도착 − 호출 시작 (50 ms 칸):')
    for bb in sorted(before):
        x=sorted(before[bb]); print('    -%.2f~: n %3d p50 %5.1f p90 %5.1f 25초과 %2d (%.0f %%)'%(bb*0.05,len(x),statistics.median(x),x[int(0.9*(len(x)-1))],sum(y>25 for y in x),100*sum(y>25 for y in x)/len(x)))
run(['1204_mux1','1204_mux2b','1204_mux2c','1204_trim1b','1204_trim2b'],'/pode2','FollowPathMPPI_G',P,'실물 12-04 G 다섯 판')
run(['1203_c1','1203_g','1203_g_order','1203_g_order2'],'/pode2','FollowPathMPPI_G',P,'실물 12-03 G (order3 뺌)')
