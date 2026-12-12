import sys, csv, re, math
for d in sys.argv[1:]:
    ev = list(csv.reader(open(d+'/events.csv')))
    rows = [r for r in csv.DictReader(open(d+'/robots.csv'))]
    out=[]
    for e in ev[1:]:
        if len(e)>4 and e[3]=='DOCKED' and 'WORK' in e[4]:
            t=float(e[0]); rob=e[2]
            # next ORDER_SENT of same robot
            nxt=next((x for x in ev[1:] if x[2]==rob and x[3]=='ORDER_SENT' and float(x[0])>t), None)
            tt=float(nxt[0]) if nxt else t
            cand=[r for r in rows if r['robot']==rob and float(r['time_s'])<=tt]
            p=cand[-1]
            y=float(p['y']); x=float(p['x'])
            exitv=re.search(r'base to (\S+?),', nxt[4]).group(1) if nxt else '?'
            out.append('%s %.1f x=%.4f y=%.4f navfn_row=%d %s exit=%s' % (rob, tt, x, y, round((y+0.15)/0.01), 'OK' if round((y+0.15)/0.01)>=57 else 'ISOLATED', exitv))
    print('==', d); print('\n'.join(out))
