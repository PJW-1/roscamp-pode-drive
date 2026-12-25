"""run.sh film을 가짜 터미널에서 돌린다. filmrun.py CMD.. ; 할 일은 환경 값 KEYS에 줄마다 "기다릴 글자|뒤 몇 초|할 일"
할 일: enter, q, ctrl-c, 또는 $로 시작하는 셸 명령. 글자는 앞 할 일을 한 뒤에 나온 것만 본다. 할 일을 한 때를 <<..>>로 찍는다"""
import os
import pty
import select
import subprocess
import sys
import time

steps = [ln.split("|", 2) for ln in os.environ["KEYS"].strip().splitlines()]
pid, fd = pty.fork()
end = time.time() + 240  # 바란 글자가 안 나와도 끝없이 기다리지 않는다
if pid == 0:
    os.execvp(sys.argv[1], sys.argv[1:])
buf, due = b"", None
while True:
    if steps and time.time() > end:
        print(f"<<!! 기다리던 글자가 없어 그만둠: {steps[0]}>>", flush=True)
        steps, due = [], None
        os.write(fd, b"\x03")
    if select.select([fd], [], [], 0.05)[0]:
        try:
            d = os.read(fd, 4096)
        except OSError:
            break
        if not d:
            break
        buf += d
        sys.stdout.buffer.write(d)
        sys.stdout.flush()
    if steps and due is None and steps[0][0].encode() in buf:
        due = time.time() + float(steps[0][1])
    if due and time.time() > due:
        do = steps.pop(0)[2]
        buf, due = b"", None
        print(f"<<{do} {time.strftime('%T')}>>", flush=True)
        if do.startswith("$"):
            subprocess.Popen(do[1:], shell=True)
        else:
            os.write(fd, {"enter": b"\n", "q": b"q\n", "ctrl-c": b"\x03"}[do])
print("film rc", os.waitstatus_to_exitcode(os.waitpid(pid, 0)[1]), "하지 못한 일", len(steps))
