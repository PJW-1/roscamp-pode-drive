"""start 넘겨받음의 호출 1~7마다 compute_ms와 그 호출이 낸 명령(v, w), odom. 인자: 판 이름들.
  source /opt/ros/jazzy/setup.bash; python3 cmd_ramp.py [인자]
bag: /home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags (환경 변수 G_FIRST_BAGS로 바꾼다). 시각은 bag 수신 시각이다.
"""
import os
from pathlib import Path as _P
_HERE = _P(__file__).resolve().parent
import sys, csv, glob, bisect
sys.path.insert(0,str(_HERE.parents[2]/'2026-12-02'/'mppi_pi4_real'/'analysis'))
from bagio import read_path, topics_of
from pathlib import Path
import math
P=Path(os.environ.get('G_FIRST_BAGS','/home/ane/ros2camp/podedrive_ws/cpu_trim_2026-12-04/pode2_bags'))
O=str(_HERE.parent/'out')
for tag in sys.argv[1:]:
    ctl='FollowPathMPPI' if tag.endswith('_L1') else 'FollowPathMPPI_G'
    bt=tag.replace('_L1','')
    have=topics_of(P/bt)
    want={f'/pode2/{ctl}/compute_ms','/pode2/cmd_vel','/pode2/optimal_trajectory','/pode2/odom'}&have
    b=read_path(P/bt,want)
    c=[(t,m.data) for t,m in b[f'/pode2/{ctl}/compute_ms']]; ct=[x[0] for x in c]
    cmd=[(t,(m.twist if hasattr(m,'twist') else m)) for t,m in b['/pode2/cmd_vel']]; cmt=[x[0] for x in cmd]
    opt=[]
    for t,m in b.get('/pode2/optimal_trajectory',[]):
        ps=m.poses
        L=sum(math.hypot(ps[i+1].pose.position.x-ps[i].pose.position.x,ps[i+1].pose.position.y-ps[i].pose.position.y) for i in range(len(ps)-1))
        opt.append((t,L))
    opt_t=[x[0] for x in opt]
    od=[(t,m.twist.twist.linear.x,m.twist.twist.angular.z) for t,m in b['/pode2/odom']]; ot=[x[0] for x in od]
    for r in csv.DictReader(open(f'{O}/takeover_{tag}.csv')):
        if r['kind']!='start': continue
        t0=float(r['t_bag']); i0=min(range(len(ct)),key=lambda i:abs(ct[i]-t0))
        print('==',tag,'넘겨받음',r['n'],'|w|',r['w_odom_h'][:6])
        for k in range(i0,min(i0+7,len(ct))):
            t=ct[k]
            j=bisect.bisect_left(cmt,t-0.004); cm=cmd[min(j,len(cmd)-1)]
            q=bisect.bisect_left(opt_t,t-0.02); L=opt[q][1] if opt and q<len(opt) and abs(opt[q][0]-t)<0.03 else None
            o=od[min(bisect.bisect_left(ot,t),len(od)-1)]
            print('   #%d %.3f  %5.1f ms | cmd v %.3f w %+.2f (dt %+.3f) | odom v %.3f w %+.2f | 최적 궤적 길이 %s'%(k-i0+1,t-ct[i0],c[k][1],cm[1].linear.x,cm[1].angular.z,cm[0]-t,o[1],o[2],'-' if L is None else '%.3f'%L))
