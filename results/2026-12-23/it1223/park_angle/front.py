import sys,math,numpy as np
sys.path.insert(0,"base/pode/pode_dock"); from pode_dock import wall as W
R="/home/ane/ros2camp/wt/data-real-1217/results/2026-12-17/real_3robot/robot/"; fx={"pode1":(1,.01),"pode2":(1.01,-.01),"pode3":(1,0)}
far=(-4.90,-1.11,-5.53,-4.20)
for (r,n,ta),f0 in zip((("pode1","P-2",1798016650.46),("pode2","P-1",1798016751.74),("pode3","P-2",1798016469.13),("pode3","P-3",1798016707.73)),far):
    z=np.load(f"{R}{r}/1223_c2c/loc_{r}_all.npz"); st=z["scan_t"]; st=st[z["keep"]] if len(st)!=len(z["ranges"]) else st; h=z["head"]
    K=np.where((st[:,2]>ta-1.2)&(st[:,2]<ta-.05))[0]; out=[]; hits=0
    for lab,fix,lim in (("raw",0,1),("fix",1,1),("raw ±8cm",0,.08),("fix ±8cm",1,.08)):
        A=[];Rs=[]
        for k in K:
            rr=z["ranges"][k].astype(float); a,b=fx[r]
            if fix: rr=(rr-b)/a
            p=W.scan_points(rr,h[0],h[1],.05,-.017,math.pi); f=W.fit_wall(p,0.)
            if f is None: continue
            u,v=p[:,0],p[:,1]; m=(abs(u*math.cos(f.angle)-v*math.sin(f.angle)-f.distance)<.006)&(abs(v)<min(lim,.25))
            c=np.polyfit(v[m],u[m],1); A.append(math.degrees(math.atan(c[0]))); Rs.append((v[m].min(),v[m].max()))
        out.append(f"{lab} {np.median(A):+.2f} (먼 벽과 {np.median(A)-f0:+.2f}) 창 {np.mean(Rs,0).round(3)} n{len(A)}/{len(K)}")
    print(r,n,"|".join(out))
