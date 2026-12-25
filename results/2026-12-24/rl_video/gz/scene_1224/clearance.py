"""지도에서 벽 · 상자까지의 여유와 가장 좁은 곳을 잰다. 저장소 맨 위에서 돌린다"""
import numpy as np, math
from scipy.ndimage import distance_transform_edt as edt
p='tools/real_pode/maps/arena_v7_fine.pgm'
raw=open(p,'rb').read(); parts=raw.split(maxsplit=4); w,h=int(parts[1]),int(parts[2]); img=np.frombuffer(parts[4][-w*h:],np.uint8).reshape(h,w)[::-1]
occ=img<100; R=0.01; O=-0.15
print('size m',w*R,h*R)
def ij(x,y): return int((y-O)/R+1e-6), int((x-O)/R+1e-6)
# 서쪽/동쪽/남쪽 벽 안쪽 면
r=ij(1.0,0.55)[0]
for y in (0.55,0.25,0.65,0.85):
    row=occ[ij(0,y)[0]]; e=np.flatnonzero(np.diff(row.astype(int))); print('y',y,'edges x',[round(O+(k+1)*R,2) for k in e])
for x in (0.3,0.49,0.6,0.7,0.85,1.0,1.3,1.645):
    col=occ[:,ij(x,0)[1]]; e=np.flatnonzero(np.diff(col.astype(int))); print('x',x,'edges y',[round(O+(k+1)*R,2) for k in e])
b=occ.copy()
boxes=[(0.78,0.92,0.644,0.734),(0.53,0.67,0.395,0.485)]
for x0,x1,y0,y1 in boxes:
    b[ij(0,y0)[0]:ij(0,y1)[0], ij(x0,0)[1]:ij(x1,0)[1]]=True
d=edt(~b)*R
for n,(x,y) in dict(start=(0.49,0.625),goal=(1.645,0.55)).items(): print(n,'clearance to nearest wall/box',round(d[ij(x,y)],3))
# 여유 최대 경로(병목)
import heapq
def widest(d,s,g):
    best=np.full(d.shape,-1.0); best[s]=d[s]; q=[(-d[s],s)]; prev={}
    while q:
        v,c=heapq.heappop(q); v=-v
        if c==g: break
        if v<best[c]: continue
        for di in(-1,0,1):
            for dj in(-1,0,1):
                n=(c[0]+di,c[1]+dj)
                if n==c or not(0<=n[0]<d.shape[0] and 0<=n[1]<d.shape[1]): continue
                nv=min(v,d[n])
                if nv>best[n]+1e-9: best[n]=nv; prev[n]=c; heapq.heappush(q,(-nv,n))
    path=[g]; 
    while path[-1]!=s: path.append(prev[path[-1]])
    return best[g],path[::-1]
v,path=widest(d,ij(0.49,0.625),ij(1.645,0.55))
print('widest bottleneck radius',round(v,3))
narrow=min(path,key=lambda c:d[c]); print('bottleneck at',round(O+(narrow[1]+.5)*R,3),round(O+(narrow[0]+.5)*R,3))
for r in range(ij(0,1.0)[0],ij(0,0.0)[0],-2):
    y=O+(r+.5)*R; print(f'{y:5.2f} '+''.join('#' if occ[r,c] else ('B' if b[r,c] else ('S' if abs(O+(c+.5)*R-0.49)<.011 and abs(y-0.625)<.011 else ('G' if abs(O+(c+.5)*R-1.645)<.011 and abs(y-0.55)<.011 else '.'))) for c in range(ij(0,0)[1]-2,ij(2.05,0)[1],2)))
