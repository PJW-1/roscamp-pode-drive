import json,glob,math,sys,numpy as np
FP=[(0.040,0.021),(0.036,0.031),(0.029,0.056),(-0.029,0.056),(-0.049,0.049),(-0.071,0.042),(-0.076,0.037),(-0.076,-0.037),(-0.071,-0.042),(-0.049,-0.049),(-0.029,-0.056),(0.029,-0.056),(0.036,-0.031),(0.040,-0.021)]
dens=[]
for (a,b),(c,d) in zip(FP,FP[1:]+FP[:1]): dens+= [(a+(c-a)*k/5,b+(d-b)*k/5) for k in range(5)]
B=np.array(dens)
obj={'상자1':(0.78,0.644,0.92,0.734),'상자2':(0.53,0.395,0.67,0.485),'남쪽 진열대 서':(0.66,0.36,1.0,0.41),'남쪽 진열대 동':(1.27,0.36,1.62,0.41),'북쪽 진열대':(0.63,0.75,1.62,0.80)}
def dist(p,r): return np.hypot(np.maximum(np.maximum(r[0]-p[:,0],p[:,0]-r[2]),0),np.maximum(np.maximum(r[1]-p[:,1],p[:,1]-r[3]),0)).min()
for f in sorted(glob.glob(sys.argv[1]+'/legs/*.json')):
    d=json.load(open(f)); best={k:(9,)for k in obj}
    for t,x,y,yaw in d['truth']:
        if not d['t_start']<=t<=d['t_end']: continue
        c,s=math.cos(yaw),math.sin(yaw); p=np.c_[x+B[:,0]*c-B[:,1]*s,y+B[:,0]*s+B[:,1]*c]
        for k,r in obj.items():
            m=dist(p,r)
            if m<best[k][0]: best[k]=(m,round(t-d['t_start'],1),round(x,2),round(y,2))
    print(f.split('_')[-1],d['status'],round(d['t_end']-d['t_start'],1),{k:(round(v[0]*100,1),*v[1:]) for k,v in best.items()})
