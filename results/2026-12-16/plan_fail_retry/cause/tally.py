import csv,sys
from collections import Counter
R=list(csv.DictReader(open(sys.argv[1])))
for kind in ('fail','plan'):
    s=[r for r in R if r['kind']==kind]; print(kind,len(s))
    for k in ('plan_base','plan_nokeep','plan_noself','plan_noscan','plan_back'): print('  ',k,Counter(r[k] for r in s))
    print('  cells base>=99',sum(int(r['cell_base'] or 0)>=99 for r in s),'nokeep',sum(int(r['cell_nokeep'] or 0)>=99 for r in s),'noscan',sum(int(r['cell_noscan'] or 0)>=99 for r in s),'back>=99',sum(int(r['cell_back'] or 0)>=99 for r in s))
    for k,n in Counter((int(r['cell_base'] or 0)>=99,)+tuple(r[c][:4] for c in ('plan_base','plan_nokeep','plan_noself','plan_noscan','plan_back')) for r in s).most_common(): print('   ',n,k)
