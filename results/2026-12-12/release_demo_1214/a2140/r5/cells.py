import sys, math
R = sys.argv[1]
def pgm(p):
    b = open(p,'rb').read()
    parts = b.split(b'\n',3)
    w,h = map(int, parts[1].split()); data = parts[3]
    assert len(data)==w*h, (len(data), w, h)
    return w,h,data
ox=oy=-0.15; res=0.01
W,H,ko = pgm(R+'/arena_v7_keepout.pgm')
_,_,st = pgm(R+'/arena_v7_a1.pgm')
def cell(x,y):  # map row 0 = top
    i=int(math.floor((x-ox)/res)); j=int(math.floor((y-oy)/res)); return i,j
def val(data,i,j): return data[(H-1-j)*W+i]
def blocked(data,i,j): return val(data,i,j) < 128
# occupied static cells list
occ=[(i,j) for j in range(H) for i in range(W) if blocked(st,i,j)]
def cx(i): return ox+(i+0.5)*res
def dist_static(x,y):
    return min(math.hypot(cx(i)-x, cx(j)-y) for i,j in occ)
def show(x0,x1,y0,y1,label):
    print(label)
    for y in [y1-k*res for k in range(int(round((y1-y0)/res))+1)]:
        row=''
        for k in range(int(round((x1-x0)/res))+1):
            x=x0+k*res; i,j=cell(x,y)
            c='#' if blocked(st,i,j) else ('K' if blocked(ko,i,j) else '.')
            row+=c
        print(f"{y:5.2f} {row}")
    print('      x from',x0,'to',x1)
# keepout bounds near W: find keepout free columns/rows
for name,(x,y) in {'truth':(1.8221,0.4226),'amcl':(1.8269,0.4141),'W':(1.887,0.495),'W_F':(1.83,0.465),'M_E':(1.645,0.55)}.items():
    i,j=cell(x,y)
    print(name,(x,y),'cell',(i,j),'keepout' if blocked(ko,i,j) else 'free', 'static' if blocked(st,i,j) else 'free', 'dist static %.3f'%dist_static(x,y))
# vertical scan at x=1.822: keepout rows
for x in (1.80,1.822,1.827,1.85):
    ys=[round(oy+(j+0.5)*res,3) for j in range(H) if blocked(ko,*cell(x,oy+(j+0.5)*res)) ]
    # group runs
    runs=[];
    for y in ys:
        if runs and abs(y-runs[-1][1]-res)<1e-6: runs[-1][1]=y
        else: runs.append([y,y])
    print('x=%.3f keepout y runs'%x, runs)
for y in (0.414,0.423,0.44,0.50,0.55):
    xs=[round(ox+(i+0.5)*res,3) for i in range(W) if blocked(ko,*cell(ox+(i+0.5)*res,y))]
    runs=[]
    for v in xs:
        if runs and abs(v-runs[-1][1]-res)<1e-6: runs[-1][1]=v
        else: runs.append([v,v])
    print('y=%.3f keepout x runs'%y, runs)
show(1.62,1.98,0.30,0.62,'map (#=static, K=keepout, .=free) 1 cm')
