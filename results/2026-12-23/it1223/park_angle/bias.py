import math,sys,numpy as np
wrap=lambda a:(a+math.pi)%(2*math.pi)-math.pi
for r in ("pode1","pode2","pode3"):
    z=np.load(f"truth_{r}.npz"); o,od=z["o"],z["od"]; g=o[:,6]>0
    o,od=o[g],od[g]; B=[];H=[]
    i=0
    while i<len(o)-1:
        j=i+1; ok=False
        while j<len(o) and o[j,0]-o[j-1,0]<.6:
            if abs(wrap(od[i:j+1,2]-od[i,2])).max()>math.radians(4): break
            if math.hypot(*(od[j,:2]-od[i,:2]))>=.25: ok=True; break
            j+=1
        if ok:
            dt=o[j,1:3]-o[i,1:3]; do=od[j,:2]-od[i,:2]
            # 몸 기준 이동 방향: 정답과 바퀴
            ym=o[i,3]+np.mean(wrap(o[i:j+1,3]-o[i,3])); yo=od[i,2]+np.mean(wrap(od[i:j+1,2]-od[i,2]))
            x=wrap(math.atan2(dt[1],dt[0])-ym)-wrap(math.atan2(do[1],do[0])-yo)
            B.append(math.degrees(wrap(x))); H.append(round(math.degrees(o[i,3])/90)*90%360); i=j
        else: i+=1
    B=np.array(B);H=np.array(H); k=abs(B)<8; print(r,"n",len(B),"진행방향-정답yaw: med %+.2f mean %+.2f se %.2f"%(np.median(B[k]),B[k].mean(),B[k].std()/k.sum()**.5),{int(h):(round(np.median(B[k&(H==h)]),2),int((k&(H==h)).sum())) for h in np.unique(H)})
