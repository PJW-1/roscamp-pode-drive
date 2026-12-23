import pickle,sys,math,numpy as np
sys.path.insert(0,"/tmp/claude-1000/s/947251910084/scratchpad/park_angle_ws/base/pode/pode_dock")
from pode_dock import wall as W
a=pickle.load(open("bags/all.pkl","rb")); fx={"pode1":(1,.01),"pode2":(1.01,-.01),"pode3":(1,0)}
for r in ("pode1","pode2","pode3"):
  for fixon in (0,1):
    fb=[(t,s.split("'")[1]) for t,s in a["pc"][f"/{r}/dock/_action/feedback"]]; O=np.array([x[:4] for x in a[r][f"/{r}/odom"]]); out=[]
    for i,(t,p) in enumerate(fb[:-1]):
        if p not in("MOVE_SIDE","REVERSE_PARKING"): continue
        e=fb[i+1][0]; R=[]
        for sd in (W.RIGHT,W.LEFT):
            L=[]
            for x in a[r][f"/{r}/scan"]:
                if t-.3<=x[0]<=e+.5:
                    rr=np.array(x[4]);  k,b=fx[r]
                    if fixon: rr=(rr-b)/k
                    f=W.fit_wall(W.scan_points(rr,x[1],x[2],x[3],-.017,math.pi),sd)
                    if f and f.span>.3:
                        j=min(np.searchsorted(O[:,0],x[0]),len(O)-1); L.append((O[j,1],O[j,2],math.degrees(f.angle),f.distance))
            if len(L)>15:
                L=np.array(L); s=np.hypot(L[:,0]-L[0,0],L[:,1]-L[0,1])*(1 if p=="MOVE_SIDE" else -1)
                if np.ptp(s)<.04: continue
                k=np.polyfit(s,L[:,3],1)[0]; mot=math.degrees(math.asin(k))*(1 if sd==W.RIGHT else -1)
                out.append((round(mot-np.median(L[:,2]),2),round(np.ptp(s),3)))
    print(r,"range_fix" if fixon else "raw",out,"mean",np.mean([o[0] for o in out]).round(2) if out else None)
