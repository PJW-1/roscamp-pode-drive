"""run.sh go를 가짜 터미널에서 돌리고 goal을 받은 뒤 정한 초에 진짜 Ctrl+C를 친다. SEC가 음수면 치지 않는다. ptyrun.py SEC CMD..."""
import os,pty,sys,time,select
sec=float(sys.argv[1]); pid,fd=pty.fork()
if pid==0: os.execvp(sys.argv[2],sys.argv[2:])
TRIG=os.environ.get('TRIG','출발 3').encode()  # 이 글자가 나온 때부터 센다(빈 값이면 처음부터)
buf=b''; t=None; sent=False
while True:
    if select.select([fd],[],[],0.1)[0]:
        try: d=os.read(fd,4096)
        except OSError: break
        if not d: break
        buf+=d; sys.stdout.buffer.write(d); sys.stdout.flush()
    if t is None and TRIG in buf: t=time.time()
    if sec>=0 and t and not sent and time.time()-t>sec: os.write(fd,b'\x03'); sent=True; print(f'<<Ctrl+C {time.strftime("%T")}>>',flush=True)
print('pty rc',os.waitstatus_to_exitcode(os.waitpid(pid,0)[1]))
