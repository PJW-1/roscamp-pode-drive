"""넘겨받음마다 순번 1~4 최대, 종류(start · mid)별 요약, 30 ms 넘은 넘겨받음 둘레의 odom 수신 간격, L1 start 줄.
  source /opt/ros/jazzy/setup.bash; python3 early_calls.py [인자]
bag: /home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags (환경 변수 G_FIRST_BAGS로 바꾼다). 시각은 bag 수신 시각이다.
"""
import os
from pathlib import Path as _P
_HERE = _P(__file__).resolve().parent
import sys, csv, glob, bisect, statistics
sys.path.insert(0,str(_HERE.parents[2]/'2026-12-02'/'mppi_pi4_real'/'analysis'))
from bagio import read_path
from handoff_classify import spearman
from pathlib import Path
P=Path(os.environ.get('G_FIRST_BAGS','/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags'))
O=str(_HERE.parent/'out')
rows=[]
for f in sorted(glob.glob(O+'/takeover_120*.csv')):
    tag=Path(f).stem[len('takeover_'):]
    ctl='FollowPathMPPI' if tag.endswith('_L1') else 'FollowPathMPPI_G'
    bagtag=tag.replace('_L1','')
    b=read_path(P/bagtag,{'/pode2/FollowPathMPPI_G/compute_ms','/pode2/FollowPathMPPI/compute_ms','/pode2/odom'})
    allc=sorted([t for t,_ in b['/pode2/FollowPathMPPI_G/compute_ms']]+[t for t,_ in b['/pode2/FollowPathMPPI/compute_ms']])
    ot=[t for t,_ in b['/pode2/odom']]
    og=[b2-a for a,b2 in zip(ot,ot[1:])]; ogm=statistics.median(og)
    for r in csv.DictReader(open(f)):
        t0=float(r['t_bag']); calls=[float(x) for x in r['calls_1_10'].split()]
        i=bisect.bisect_left(allc,t0-1e-6)
        idle=t0-allc[i-1] if i>0 else None
        a=bisect.bisect_left(ot,t0-0.1); z=bisect.bisect_right(ot,t0+0.35)
        gmax=max((ot[k+1]-ot[k] for k in range(a,min(z,len(ot)-1))),default=0)
        rows.append(dict(tag=tag,grp='L1' if tag.endswith('_L1') else 'G',kind=r['kind'],n=r['n'],early=max(calls[:4]),c2=calls[1] if len(calls)>1 else None,idle=idle,
                         w=abs(float(r['w_odom_h'])) if r['w_odom_h'] else None,rot=float(r['rot_dur']) if r['rot_dur'] else None,gmax=gmax,ogm=ogm,calls=r['calls_1_10']))
for g in ('G','L1'):
    rs=[r for r in rows if r['grp']==g]
    print('==',g,'넘겨받음',len(rs))
    for kind in ('start','mid'):
        k=[r for r in rs if r['kind']==kind]
        print('  %s n %d | 순번 1~4 최대 p50 %.1f | 30 ms 넘음 %d'%(kind,len(k),statistics.median(r['early'] for r in k),sum(r['early']>30 for r in k)))
    x=[r for r in rs if r['idle'] is not None and r['w'] is not None]
    print('  Spearman(|odom w|, 순번 1~4 최대) %.2f n %d'%(spearman([r['w'] for r in x],[r['early'] for r in x]),len(x)))
print('== 순번 1~4 최대가 30 ms 넘은 넘겨받음: odom 수신 간격 최대(−0.1~+0.35 s) / 판 중앙값')
for r in rows:
    if r['early']>30: print('  ',r['tag'],r['n'],r['kind'],'early %.1f'%r['early'],'w',r['w'],'rot',r['rot'],'odom gap max %.3f (p50 %.3f)'%(r['gmax'],r['ogm']),'|',r['calls'])
print('== L1 start'); 
for r in rows:
    if r['grp']=='L1' and r['kind']=='start': print('  ',r['n'],'w',r['w'],'|',r['calls'])
