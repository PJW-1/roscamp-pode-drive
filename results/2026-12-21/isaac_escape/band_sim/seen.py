"""How much of the waiting time the person is in the camera, by waiting place: python seen.py SEED N spec..."""
import sys, math, torch
torch.set_num_threads(1)
import sim, person_band as B, vision_sim as V
for text in sys.argv[3:]:
    src,spec=B.parse_band(text); tr=[]; n=int(sys.argv[2])
    r,out,T,(d,speed,pause,route)=sim.run(n,int(sys.argv[1]),rule=1,source=src,spec=spec,trace=tr)
    s=torch.stack([a[0] for a in tr]); pp=torch.stack([a[1] for a in tr]); xy=torch.stack([a[2] for a in tr]); al=torch.stack([a[3] for a in tr])
    P,C,N=sim.path[route],sim.cum[route],sim.npts[route]
    lidar=torch.full((n,360),math.inf); fov=torch.full((n,),math.radians(30))
    vis=[]
    for i in range(len(tr)):
        _,yaw=B.path_poses(P,C,N,s[i][:,None])
        vis.append(V.candidate_truth(xy[i],yaw[:,0],pp[i][:,None],torch.zeros(n,1),torch.zeros(n,1,2),torch.full((n,1),0.04),torch.ones(n,1,dtype=torch.bool),lidar,fov)[2][:,0])
    vis=torch.stack(vis)
    still=al[1:]&((s[1:]-s[:-1]).abs()<2e-4)&(s[1:]>0.02)
    v=vis[1:]
    go=[]; blind=[]
    for e in range(n):
        idx=still[:,e].nonzero()[:,0]
        if len(idx)<10 or out[e]!=0: continue
        last=int(idx[-1]); seen=v[:last+1,e].nonzero()[:,0]
        go.append(bool(v[last,e])); blind.append((last-int(seen[-1]))*0.05 if len(seen) else 99.)
    b=torch.tensor(blind)
    print("%-42s coll %.1f timeout %.1f | waiting steps with the person in view %.1f %% | last standing step before moving on (successes) in view %.1f %%, unseen for s p50 %.2f p90 %.2f (%d waits)"%(text,r["collision"],r["timeout"],100*v[still].float().mean(),100*sum(go)/len(go),b.quantile(.5),b.quantile(.9),len(go)),flush=True)
