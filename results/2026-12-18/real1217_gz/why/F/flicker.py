"""on_costmap(청소 로봇 전역 비용 지도 치명 칸)에 한 점 둘레 3 cm 안 칸이 있었는지 바뀐 때만 적는다.
쓰는 법: python flicker.py <out/판 폴더> x y t0 t1"""
import gzip,json,sys,math
f,x,y,t0,t1=sys.argv[1],*map(float,sys.argv[2:6]); R=0.03
last=None; hits=n=0; tr=[]
for l in gzip.open(f+"/fleet_record.jsonl.gz","rt",encoding="utf-8"):
    if '"on_costmap"' not in l: continue
    r=json.loads(l)
    if not t0<=r["t"]<=t1: continue
    _,res,ox,oy,w,h,runs=r["args"]
    ci,cj=int((x-ox)/res),int((y-oy)/res); s=int(R/res)+1
    want={j*w+i for j in range(cj-s,cj+s+1) for i in range(ci-s,ci+s+1) if math.dist((ox+(i+.5)*res,oy+(j+.5)*res),(x,y))<=R}
    on=any(any(a<=c<a+k for c in want) for a,k in runs)
    n+=1; hits+=on
    if on!=last: tr.append(f"{r['t']:.1f}:{'있음' if on else '없음'}"); last=on
print(f"{f.split('/')[-1]} ({x}, {y}) {t0}~{t1} s: {hits}/{n}장 ->", " ".join(tr))
