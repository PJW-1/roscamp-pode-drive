"""주차 도킹 되풀이 시험: mc.py <잡음 이름> <설정들> <횟수> <프로세스 수> [이름=값 ...]"""
import cv2,math,sys,os,json,collections,dataclasses,numpy as np
from multiprocessing import Pool
PK=os.environ["PKG"]; sys.path[:0]=[PK,PK+"/test"]
from pode_dock import aruco,fsm as F,geometry as g,wall as W
from pode_dock.params import DockParams
from test_aruco import K,D0,FACING,rot_y
cv2.setNumThreads(1)
CAM=dict(np.load("cam.npz"))
NOISE={"half":(.05,.25),"fit":(.10,.50),"double":(.20,1.0)}   # (장마다 px, 천천히 변하는 px)
E=dict(tau=1.0,dead=.2,lag=.08,cam_delay=.1,mount=1.0,lidar_sd=.7,lidar_mean=0.,turn_mean=-1.2,turn_sd=.7,wmin=0.,appr=2.5,appr_sd=1.,mount_mean=.6,bad=.15)
class SlowWall(F.DockFsm):
    """B: 180도 앞에 제자리에서 벽에 맞춤(시험용. 제품 코드에는 없음)."""
    def _park_wall_check(self,now,odom):
        tol=math.radians(self.p.wall_tol_deg)
        if self._fix_yaw is not None:
            e=g.wrap(self._fix_yaw-odom.yaw)
            if not g.within(e,tol): return self._id1_turn(e,self.p.min_angular)
            self._fix_yaw=None; return self._wall_enter(F.WALL_CHECK,now)
        done,a=self._wall_measure(now,W.FRONT)
        if not done: return F.ZERO
        v=self._wall_values
        if a is None: return self._park_begin_turn(now,odom,v,0.)
        if g.within(a,tol) or self._fixes>=self.p.wall_max_fixes: return self._park_begin_turn(now,odom,v._replace(heading=a),0.)
        self._fixes+=1; self._fix_yaw=g.wrap(odom.yaw-a); return F.ZERO
O={"final_rotate_offset_deg":1.3}
SET={"now+o":(O,F.DockFsm),"A+o":({"final_heading_tolerance_deg":1.5,**O},F.DockFsm),"B+o":({"park_turn_fix":"wall",**O},SlowWall),"Cwall+o":({"park_turn_fix":"wall",**O},F.DockFsm),"Cmark+o":({"park_turn_fix":"marker",**O},F.DockFsm),"now":({},F.DockFsm),"A":({"final_heading_tolerance_deg":1.5},F.DockFsm),"A2":({"final_heading_tolerance_deg":2.0},F.DockFsm),
 "B":({"park_turn_fix":"wall"},SlowWall),"Cwall":({"park_turn_fix":"wall"},F.DockFsm),"Cmark":({"park_turn_fix":"marker"},F.DockFsm),
 "A+Cwall":({"final_heading_tolerance_deg":1.5,"park_turn_fix":"wall"},F.DockFsm)}
def dock(a):
    name,noise,seed,env=a; ch,cls=SET[name]; R=np.random.default_rng(seed)
    sw,ss=NOISE[noise]; p=DockParams(dock_markers=["P-1:2"],**ch)
    cam=CAM[f"pode{R.integers(1,3)}" if R.random()<env["bad"] else "pode3"]; k0=R.integers(50,len(cam)-1800); t0=100.; ct=cam[k0:k0+1800]-cam[k0,1]+t0-.05
    h0=math.radians(R.uniform(-15,15)); d0=R.uniform(.20,.28); y0=R.uniform(-.02,.02)
    x,y,yaw=-d0*math.cos(h0),-d0*math.sin(h0)+y0,h0
    mount=math.radians(R.normal(env["mount_mean"],env["mount"])); appr=math.radians(R.normal(env["appr"],env["appr_sd"])); lid=math.radians(env["lidar_mean"]+R.normal(0,env["lidar_sd"])); sc=1+R.normal(env["turn_mean"],env["turn_sd"])/180
    rl=np.random.default_rng(seed+10**6); slow=rl.normal(0,ss,(4,2)); tl=t0
    fsm=cls(p,"P-1",t0); ox,oy,oyaw=x,y,yaw; v=w=0.; q=collections.deque([(0.,0.,0.)]); hist=collections.deque(maxlen=60)
    frame=None; ci=0; scan=None; ns=t0; t=t0; cmd=(0.,0.); flips=0; last=0.; entered=False; ph_t=collections.Counter(); res=None; hturn=None; n=0
    while t<t0+130:
        # 카메라
        while ci<len(ct) and max(ct[ci])+.015<=t:
            st=ct[ci,1]; ci+=1
            i=min(max(int(round((t-(st-env["cam_delay"]))/.01)),0),len(hist)-1) if hist else 0
            X,Y,H=hist[-1-i] if hist else (x,y,yaw)
            dt=max(st-tl,0.); tl=st; r=math.exp(-dt/env["tau"]); slow=r*slow+math.sqrt(1-r*r)*rl.normal(0,ss,(4,2)); wn=rl.normal(0,sw,(4,2))
            f=-math.cos(H)*X-math.sin(H)*Y; l=math.sin(H)*X-math.cos(H)*Y; h=g.wrap(H)+mount+(appr if fsm.phase in (F.WAIT_MARKER,F.APPROACH) else 0.); mk=()
            if f>.05 and abs(math.atan2(l,f))<math.radians(24) and abs(h)<1.05:
                rv,_=cv2.Rodrigues(rot_y(-h)@FACING); c=cv2.projectPoints(aruco.OBJECT_POINTS,rv,np.array([l,0,f]),K,D0)[0].reshape(4,2)+slow+wn
                ok,rv,tv=cv2.solvePnP(aruco.OBJECT_POINTS,c,K,D0,flags=cv2.SOLVEPNP_IPPE_SQUARE); po=aruco.pose_from_pnp(2,rv,tv)
                if po: mk=(po,)
            frame=F.Frame(st,mk)
        if t>=ns:
            ns+=.075
            if fsm.phase==F.WALL_CHECK:
                vv=np.linspace(-.115,.13,125); d=.035-x; u=(d+math.sin(yaw)*0)/math.cos(yaw)*np.ones_like(vv)
                # 벽 x=.035(세상), 몸 기준 점
                wy=np.linspace(y-.13,y+.13,125); dx=.035-x; dy=wy-y; px=math.cos(yaw)*dx+math.sin(yaw)*dy; py=-math.sin(yaw)*dx+math.cos(yaw)*dy
                rr=np.hypot(px,py)+rl.normal(0,.002,125); th=np.arctan2(py,px)-lid
                scan=F.Scan(t,np.column_stack((rr*np.cos(th),rr*np.sin(th))))
        if n%5==0:
            s=fsm.step(t,F.Odom(t-.02,ox,oy,oyaw,v,w),frame,False,scan)
            if s.phase!=F.SEARCH: ph_t[s.phase]+=.05
            if s.phase in (F.FINAL_HEADING_ALIGN,F.ADJUST_FORWARD):
                if fsm.filtered_heading is not None and abs(fsm.filtered_heading)<=p.final_heading_tolerance_deg: entered=True
                if s.cmd and s.cmd.w:
                    if last and entered and s.cmd.w*last<0: flips+=1
                    last=s.cmd.w
            if s.phase==F.ROTATE_180 and hturn is None: hturn=yaw
            if s.cmd is not None: cmd=(s.cmd.v,s.cmd.w)
            if s.result: res=s.result; break
        n+=1; q.append((t,*cmd))
        while len(q)>1 and q[1][0]<=t-env["dead"]: q.popleft()
        k=.01/env["lag"]; v+=(q[0][1]-v)*k; w+=(q[0][2]-w)*k
        if abs(w)<1e-4: w=0.
        mv=v if abs(v)>.002 else 0.; mw=w if (abs(w)>=env["wmin"] or mv) else 0.
        hist.append((x,y,yaw)); x+=mv*math.cos(yaw)*.01; y+=mv*math.sin(yaw)*.01; yaw+=mw*sc*.01
        ox+=mv*math.cos(oyaw)*.01; oy+=mv*math.sin(oyaw)*.01; oyaw+=mw*.01; t+=.01
    if res is None: return dict(ok=False,phase=fsm.phase,reason="NONE",flips=flips,seed=seed)
    return dict(ok=res.success,phase=res.phase,reason=res.reason,flips=flips,seed=seed,T=t-t0,fa=ph_t[F.FINAL_HEADING_ALIGN],af=ph_t[F.ADJUST_FORWARD],
      yaw=math.degrees(math.remainder(yaw-math.pi,2*math.pi)),rep=res.error_yaw_deg,h=None if hturn is None else math.degrees(g.wrap(hturn)),ap=ph_t[F.APPROACH])
def summ(name,noise,R):
    ok=[r for r in R if r["ok"]]; V=[r for r in R if r["ok"] or r["phase"] in (F.FINAL_HEADING_ALIGN,F.ADJUST_FORWARD)]
    late=[r for r in R if not r["ok"] and r["phase"] in (F.FINAL_HEADING_ALIGN,F.ADJUST_FORWARD)]
    P=lambda k,q:np.percentile([r[k] for r in ok],q); y=np.abs([r["yaw"] for r in ok]); to=sum(r["reason"]=="TIMEOUT" for r in late)
    oth=collections.Counter((r["phase"],r["reason"]) for r in R if not r["ok"] and r not in late); b=np.mean([r["flips"]>=3 for r in V])*100; f1=np.mean([r["flips"]>=1 for r in V])*100
    print(f"#{noise} {name:8s} 떨림{b:.1f}% TO{to} CAM{len(late)-to} T{P('T',50):.1f}/{P('T',95):.1f} 실제 중앙{np.median(y):.2f} 95%{np.percentile(y,95):.2f} 최대{y.max():.2f} 평균{np.mean([r['yaw'] for r in ok]):+.2f}" if os.environ.get("S") else f"{noise:6s} {name:8s} n{len(R)} 성공{len(ok)} 정렬도달{len(V)} | 정렬TIMEOUT {to} 정렬CAM_LOST {len(late)-to} | 부호바뀜>=1 {f1:.0f}% >=3 {b:.1f}% 최대{max(r['flips'] for r in V)} | FA {P('fa',50):.1f}/{P('fa',90):.1f}/{P('fa',100):.1f} AF {P('af',50):.2f}/{P('af',90):.1f}/{P('af',100):.1f} | 전체 {P('T',50):.1f}/{P('T',95):.1f}s | 실제각 |중앙|{np.median(y):.2f} 95%{np.percentile(y,95):.2f} 최대{y.max():.2f} 평균{np.mean([r['yaw'] for r in ok]):+.2f} | 보고 sd{np.std([r['rep'] for r in ok]):.2f} | 앞단계 {dict((k[0]+':'+k[1],v) for k,v in oth.items())}",flush=True)
if __name__=="__main__":
    noise,sets,N,np_=sys.argv[1],sys.argv[2].split(","),int(sys.argv[3]),int(sys.argv[4]); env=dict(E)
    for a in sys.argv[5:]:
        k,v=a.split("="); 
        if k=="sigma": NOISE[noise]=tuple(map(float,v.split("/")))
        else: env[k]=float(v)
    with Pool(np_) as P:
        for s in sets: 
            R=P.map(dock,[(s,noise,i,env) for i in range(N)],chunksize=5); summ(s,noise,R)
            json.dump(R,open(f"out_{noise}_{s}_{'_'.join(sys.argv[5:]).replace('/','-')}.json","w"))
