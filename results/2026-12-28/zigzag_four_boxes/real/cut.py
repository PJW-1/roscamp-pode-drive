# bag에서 한 구간만 잘라 새 bag으로 쓴다. 구간 앞의 tf_static · 지도 · 자세처럼 한 번만 나오는 것은 마지막 값을 구간 맨 앞에 넣는다: cut.py <in> <out> t0 t1
import sys,rosbag2_py as rb
i,o,a,b=sys.argv[1],sys.argv[2],int(float(sys.argv[3])*1e9),int(float(sys.argv[4])*1e9)
r=rb.SequentialReader(); r.open(rb.StorageOptions(uri=i,storage_id="mcap"),rb.ConverterOptions("cdr","cdr"))
T=r.get_all_topics_and_types(); w=rb.SequentialWriter(); w.open(rb.StorageOptions(uri=o,storage_id="mcap"),rb.ConverterOptions("cdr","cdr"))
latched=set()
for t in T:
    w.create_topic(t)
    if any("transient" in str(getattr(q,"durability","")).lower() for q in t.offered_qos_profiles): latched.add(t.name)
last={}; n={}; done=False
def flush():
    for k,d in last.items(): w.write(k,d,a); n[k]=n.get(k,0)+1
while r.has_next():
    k,d,t=r.read_next()
    if t<a:
        if k in latched: last[k]=d
        continue
    if not done: flush(); done=True
    if t>b: break
    w.write(k,d,t); n[k]=n.get(k,0)+1
print("늘 남는 토픽",sorted(latched)); print(len(n),"토픽",sum(n.values()),"개"); print(" ".join(f"{k}={v}" for k,v in sorted(n.items())))
