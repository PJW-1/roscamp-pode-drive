import os,sys
src=open('why.py').read().split("rows=[];last=None")[0].replace('t1=T(os.environ["A"]); t2=t1+float(os.environ["N"])','')
import subprocess,rosbag2_py,re
f=sys.argv[1]; tag=re.sub(r'\.mcap.*','',os.path.basename(f)); p=f
if f.endswith('.zst'):
    p=f'old/{tag}.mcap'; subprocess.run(['zstd','-dqf',f,'-o',p],check=True)
try:
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=p,storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    tp=[t.name for t in r.get_all_topics_and_types()]; del r
except Exception as e: print('#',tag,'못 읽음',str(e)[:60]); sys.exit()
for ns in sorted({t.split('/')[1] for t in tp if t.endswith('/scan')}):
    if f'/{ns}/odom' not in tp or f'/{ns}/tf' not in tp: continue
    sys.argv=['x',tag,ns,p]; g={}
    exec(src,g); od,mo,sc,bisect,comp,w,np,math,time,minimize,cost,dist=[g[k] for k in('od','mo','sc','bisect','comp','w','np','math','time','minimize','cost','dist')]
    if not od or not mo: continue
    ko=g['ko'];km=g['km']; seg=[];cur=[]
    for s in sc:
        i=bisect.bisect_right(ko,s[0])-1;j=bisect.bisect_right(km,s[0])-1
        if i<0 or j<0: continue
        a=comp(mo[j][1:],od[i][1:]); ok=.6<a[0]<1.7 and .80<a[1]<.97 and abs(a[2])>2.6
        if ok and (not cur or s[0]-cur[-1][0]<1.): cur.append((s[0],s,a,od[i][1:],j))
        elif ok: seg.append(cur);cur=[(s[0],s,a,od[i][1:],j)]
    seg.append(cur)
    for c in seg:
        if len(c)<25 or not(c[0][2][0]>1.5 and c[-1][2][0]<.8): continue
        R=[];prev=None
        for t,s,a0,o,j in c:
            a=s[1]+s[2]*np.arange(len(s[3]))+math.pi;k=np.isfinite(s[3])&(s[3]>.05)&(s[3]<2.6);P=np.c_[s[3][k]*np.cos(a[k])-.017,s[3][k]*np.sin(a[k])]
            q0=[a0,(a0[0],a0[1]-.03,a0[2]),(a0[0]-.05,a0[1]-.02,a0[2]),(a0[0]+.05,a0[1]-.02,a0[2])]
            b=min((minimize(cost,q,args=(P,),method='Nelder-Mead',options=dict(initial_simplex=[q,(q[0]+.03,q[1],q[2]),(q[0],q[1]+.02,q[2]),(q[0],q[1],q[2]+.08)],maxiter=130)) for q in q0),key=lambda r:r.fun).x
            R.append((t,*b,*a0,o[2],np.mean(dist(b,P)<.03),j))
        R=np.array(R); hit=np.median(R[:,8])
        dd=np.array([w(x) for x in (R[:,3]-R[:,7])-(R[0,3]-R[0,7])]); dd=np.degrees(dd)   # + = 실제가 바퀴 계산보다 왼쪽
        z=lambda lo,hi:(R[:,1]>=lo)&(R[:,1]<hi); ref=dd[z(1.52,1.72)]; ref=np.median(ref) if len(ref) else 0.
        m=lambda q:(np.median(dd[q])-ref) if q.any() else float('nan'); safe=R[:,1]>.9
        he=np.degrees([w(x) for x in R[:,6]-R[:,3]]); se=100*(R[:,5]-R[:,2])
        um=len({round(mo[int(j)][1],5) for j in R[:,9]})
        print(f'{time.strftime("%m-%d %H:%M:%S",time.localtime(c[0][0]))} {ns:10s} {tag[:30]:30s} | 실제가 더 왼쪽: x1.4 {m(z(1.3,1.45)):+5.1f} x1.2 {m(z(1.1,1.3)):+5.1f} x1.0 {m(z(.9,1.1)):+5.1f} 도 | AMCL 방향오차 x1.0 {np.median(he[z(.9,1.1)]) if z(.9,1.1).any() else float("nan"):+5.1f} | 옆오차 x1.0 {np.median(se[z(.9,1.1)]) if z(.9,1.1).any() else float("nan"):+5.1f} cm | 실제 y 최소 {R[safe,2].min():.3f} | 보정 {um}번 | 맞음 {hit:.2f}',flush=True)
if p!=f: os.remove(p)
