"""12-23 주차 네 번: 먼 벽만 본 방향과 바퀴를 (a)돌기 전 (b)돈 뒤 (c)후진 뒤에 견준다."""
import sys,math,numpy as np
sys.path.insert(0,"loc/loc_score"); sys.path.insert(0,"base/pode/pode_dock")
import truth as T, bagdata as bd
from pode_dock import wall as W
from types import SimpleNamespace
R="/home/ane/ros2camp/wt/data-real-1217/results/2026-12-17/real_3robot/robot/"
F=T.Field(); T.RANGE_FIX["pode3"]=(1.0,0.0); w=lambda a:(a+180)%360-180
def line(p,yaw,axis):
    """지도 방향으로 돌린 점에서 가장 긴 먼 직선(북쪽 벽)의 기울기(도)."""
    return None
D=(("pode1","P-2",1798016650.46,1798016664.92,1798016668.96,-1.86),("pode2","P-1",1798016751.74,1798016766.14,1798016770.28,-.61),("pode3","P-2",1798016469.13,1798016483.58,1798016487.63,-2.26),("pode3","P-3",1798016707.73,1798016722.13,1798016726.13,-1.89))
for r,n,ta,tb,tc,mk in D:
    z=np.load(f"{R}{r}/1223_c2c/loc_{r}_all.npz"); d=SimpleNamespace(**{k:z[k] for k in z.files})
    if len(d.scan_t)!=len(d.ranges): d.scan_t=d.scan_t[d.keep]
    a,b=T.RANGE_FIX[r]; raw=d.ranges.copy(); d.ranges=(d.ranges-b)/a
    o0=np.load(f"truth_{r}.npz"); 
    row={}
    for nm,lo,hi in (("a",ta-1.2,ta-.05),("b",tb-.25,tb+.05),("c",tc,tc+2)):
        res={}
        for lab,rmin,rng in (("all",.10,d.ranges),("far.4",.4,d.ranges),("far.7",.7,d.ranges),("far.4raw",.4,raw)):
            T.R_MIN=rmin; Y=[];H=[];N=[]
            for k in np.where((d.scan_t[:,2]>lo)&(d.scan_t[:,2]<hi))[0]:
                dd=SimpleNamespace(**vars(d)); dd.ranges=rng; p=T.points(dd,k)
                i=np.argmin(abs(o0["o"][:,0]-d.scan_t[k,0])); q0=o0["o"][i,1:4]
                q,hit,c,_,_=T.fit(F,p,T.spread(q0)); Y.append(math.degrees(q[2]));H.append(hit);N.append(len(p))
            res[lab]=(np.median(Y),np.ptp(Y),np.mean(H),np.mean(N))
        sel=np.where((d.scan_t[:,2]>lo)&(d.scan_t[:,2]<hi))[0]
        od=math.degrees(np.median(np.unwrap(bd.interp_pose(d.scan_t[sel,0],d.odom[:,0],d.odom[:,1:4])[:,2])))
        fr=[W.fit_wall(W.scan_points(raw[k],d.head[0],d.head[1],.05,-.017,math.pi),0.) for k in sel] if nm=="a" else []
        row[nm]=(res,od,np.median([math.degrees(f.angle) for f in fr if f]) if nm=="a" else None)
    print("==",r,n,"마커 끝 각도",mk)
    for nm,base in (("a",-90),("b",90),("c",90)):
        res,od,fr=row[nm]; print("  ",nm," ".join(f"{l} {w(v[0]-base):+.2f}(±{v[1]/2:.2f},hit{v[2]:.2f},n{v[3]:.0f})" for l,v in res.items()),"" if fr is None else f"| FRONT fit {fr:+.2f}")
    for l in ("all","far.4","far.7","far.4raw"):
        g=lambda p,q:w(row[q][0][l][0]-row[p][0][l][0]); oo=lambda p,q:w(row[q][1]-row[p][1])
        print(f"   {l}: 돌기 a->b 라이다 {g('a','b')%360:.2f} 바퀴 {oo('a','b')%360:.2f} 차 {w(g('a','b')-oo('a','b')):+.2f} | 후진 b->c 라이다 {g('b','c'):+.2f} 바퀴 {oo('b','c'):+.2f} | a->c 차 {w(g('a','c')-oo('a','c')):+.2f}")
