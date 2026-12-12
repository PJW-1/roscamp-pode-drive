import sys
R=sys.argv[1]
def pgm(p):
    b=open(p,'rb').read(); parts=b.split(b'\n',3); w,h=map(int,parts[1].split()); return w,h,parts[3]
W,H,ko=pgm(R+'/arena_v7_keepout.pgm')
print('size',W,H)
def blk(i,j): return ko[(H-1-j)*W+i]<128
for i in (172,180,190,196,197,198,200,203,205):
    s=''.join('K' if blk(i,j) else '.' for j in range(45,72))
    print('i=%d x[%.2f,%.2f) j45..71 (y from %.2f):'%(i,-0.15+i*0.01,-0.15+(i+1)*0.01,-0.15+45*0.01), s)
# first free j above the low keepout block for column 197
for i in (197,):
    for j in range(45,72):
        if not blk(i,j): print('first free row at i',i,'j',j,'y range [%.2f,%.2f)'%(-0.15+j*0.01,-0.15+(j+1)*0.01)); break
for j in (56,57,58,59,60):
    xs=[i for i in range(W) if blk(i,j)]
    print('j=%d y[%.2f,%.2f) keepout i from %d (x %.2f)'%(j,-0.15+j*0.01,-0.15+(j+1)*0.01, min(xs), -0.15+min(xs)*0.01))
