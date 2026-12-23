"""같은 순간들에서, 주변 지도를 벽·진열대에 맞춰 위치를 다시 찾으면 참 위치와 얼마나 맞나(읽기만)."""
# 쓰기: PYTHONPATH=pc/fleet_core refind.py <판 이름> [end | start] [판 뿌리 이름]  (end = 에이전트 후진이 끝난 때, start = 에이전트가 맡은 때)
import csv, json, math, os, sys, time
from bisect import bisect_left
import numpy as np
from fleet_core.fleet_map import load_fleet_map
from fleet_core.traffic.zone.clean_avoid import LethalMap
B=os.path.expanduser('~/gz_runs/'+(sys.argv[3] if len(sys.argv)>3 else 'agentcmp2')); run=sys.argv[1]; WHEN=sys.argv[2] if len(sys.argv)>2 else 'end'; site=load_fleet_map('v7')
FIT_M=float(os.environ.get('FIT_M','9'))  # 맞는 정도를 재는 반지름(m). 기본은 local costmap 창 전체. 0.7은 처음 문서에 잘못 적은 범위
LOST_FIT,SURE_GAP=0.18,0.13  # README.md: agentcmp2를 보고 정한 뒤, 다른 판을 보기 전에 커밋
def dense(r,step=0.01):
    x0,y0,x1,y1=r; nx=max(2,int((x1-x0)/step)+1); ny=max(2,int((y1-y0)/step)+1)
    X=np.linspace(x0,x1,nx); Y=np.linspace(y0,y1,ny)
    return np.vstack([np.c_[X,np.full(nx,y0)],np.c_[X,np.full(nx,y1)],np.c_[np.full(ny,x0),Y],np.c_[np.full(ny,x1),Y]])
W=np.vstack([dense(site.bounds()),*(dense(s) for s in site.shelves)])
G=0.01; PAD=0.6; bx=site.bounds(); gx=np.arange(bx[0]-PAD,bx[2]+PAD,G); gy=np.arange(bx[1]-PAD,bx[3]+PAD,G)
F=np.full((len(gy),len(gx)),9.,dtype=np.float32)
for k in range(0,len(gy)):
    d=(gx[:,None]-W[None,:,0])**2+(gy[k]-W[None,:,1])**2; F[k]=np.sqrt(d.min(1))
def look(P):
    i=np.clip(((P[...,1]-gy[0])/G+.5).astype(int),0,len(gy)-1); j=np.clip(((P[...,0]-gx[0])/G+.5).astype(int),0,len(gx)-1); return F[i,j]
truth={}
for d in csv.DictReader(open(f'{B}/{run}/truth.csv')): truth.setdefault(d['robot'],[]).append(tuple(float(d[k]) for k in ('t','x','y','yaw')))
def near(rows,t):
    i=bisect_left(rows,(t,)); return min(rows[max(0,i-1):i+1],key=lambda r:abs(r[0]-t))
ev=[(float(d['t']),d['source'],d['code'],d['detail']) for d in csv.DictReader(open(f'{B}/{run}/fleet_events.csv'))]
maps={}; said={}; todo=[(e[1],e[0],'start') for e in ev if e[2]=='AGENT_TRIGGER'] if WHEN=='start' else []
for l in open(f'{B}/{run}/fleet_record.jsonl'):
    if '"on_robot_state"' in l: d=json.loads(l); said.setdefault(d['args'][0],[]).append((d['t'],*d['args'][1:4]))
    elif '"on_local_costmap"' in l:
        d=json.loads(l); maps[d['args'][0]]=(d['t'],d['args'])
        for x in [x for x in todo if x[0]==d['args'][0] and d['t']-d['args'][8]>=x[1]]:
            todo.remove(x); robot,res,ox,oy,w,h,runs,tf,age=d['args']; t=d['t']-age; q=near(said[robot],t)[1:]; p=near(truth[robot],t)
            m=LethalMap.from_runs(res,ox,oy,w,h,runs,t); c=np.fromiter(m.cells,dtype=np.int64,count=len(m.cells))
            od=np.c_[ox+(c%w+.5)*res, oy+(c//w+.5)*res]-0; co,si=math.cos(tf[2]),math.sin(tf[2])
            mp=np.c_[tf[0]+od[:,0]*co-od[:,1]*si, tf[1]+od[:,0]*si+od[:,1]*co]-np.array(q[:2])
            mp=mp[np.hypot(*mp.T)<FIT_M]; c0,s0=math.cos(-q[2]),math.sin(-q[2]); body=np.c_[mp[:,0]*c0-mp[:,1]*s0, mp[:,0]*s0+mp[:,1]*c0]; body=body[np.hypot(*body.T)<0.7]
            t0=time.time(); D=np.arange(-0.36,0.361,0.03); best=[]
            for a in np.radians(np.arange(0,360,4)):
                R=np.c_[body[:,0]*math.cos(a)-body[:,1]*math.sin(a), body[:,0]*math.sin(a)+body[:,1]*math.cos(a)]
                for dx in D:
                    P=R[None]+np.stack([np.full(len(D),q[0]+dx),q[1]+D],1)[:,None]; s=np.exp(-(look(P)/0.03)**2).mean(1)
                    best+=[(float(v),q[0]+dx,q[1]+y,a) for v,y in zip(s,D)]
            best.sort(reverse=True); b=best[0]
            for step in (0.01,0.005):
                cand=[]
                for a in b[3]+np.radians(np.arange(-4,4.1,1)):
                    R=np.c_[body[:,0]*math.cos(a)-body[:,1]*math.sin(a), body[:,0]*math.sin(a)+body[:,1]*math.cos(a)]
                    for dx in np.arange(-3,4)*step:
                        for dy in np.arange(-3,4)*step: cand.append((float(np.exp(-(look(R+np.array([b[1]+dx,b[2]+dy]))/0.02)**2).mean()),b[1]+dx,b[2]+dy,a))
                b=max(cand)
            other=next((o for o in best if math.dist(o[1:3],best[0][1:3])>0.1 or abs(math.remainder(o[3]-best[0][3],math.tau))>math.radians(20)),None)
            e=lambda x:(math.dist(x[:2],p[1:3])*100,math.degrees(abs(math.remainder(x[2]-p[3],math.tau))))
            now=float(np.exp(-(look(mp+np.array(q[:2]))/0.03)**2).mean())
            gap=best[0][0]-(other[0] if other else 0.0); call='FIX' if now<LOST_FIT and gap>=SURE_GAP else 'LOST' if now<LOST_FIT else 'keep'
            if os.environ.get('MODULE'):  # 관제 코드(agent_recovery/pose_fit.py)가 같은 순간에 같은 판정을 내나
                from fleet_core.agent_recovery import pose_fit as PF; from fleet_core.agent_recovery.local_map import LocalMap, NearView
                n=NearView(LocalMap(m,tuple(tf)),q); f2=PF.fit(n,PF.walls_of(site)); (b2,g2)=PF.search(n,PF.walls_of(site))
                c2='FIX' if f2<LOST_FIT and g2>=PF.SURE_GAP else 'LOST' if f2<LOST_FIT else 'keep'
                print('ROW MODULE',run,x[2],robot,'t=%.1f'%t,'SAME' if c2==call else 'DIFFERENT',call,c2,'fit %.4f %.4f gap %.4f %.4f'%(now,f2,gap,g2),'pose apart %.1f cm %.1f deg'%(100*math.dist(b[1:3],b2[:2]),math.degrees(abs(math.remainder(b[3]-b2[2],math.tau)))),'err %.1f cm %.1f deg'%e(b2)); continue
            print('ROW',run,x[2],robot,'t=%.1f'%t,'known err %.0f cm %.0f deg (fit %.2f)'%(*e(q),now),'| refound err %.1f cm %.0f deg (fit %.2f, 2nd %.2f)'%(*e(b[1:]),best[0][0],other[0]),'cells',len(body),call,'%.1f s'%(time.time()-t0),flush=True)
    elif WHEN=='end' and '"on_retreat_result"' in l:
        d=json.loads(l); r,t=d['args'][0],d['t']
        act=[e for e in ev if e[1]==r and e[2]=='AGENT_ACT' and e[0]<=t and t-e[0]<15]
        if act and 'back_up' in act[-1][3] and d['args'][2]: todo.append((r,t,'end'))
