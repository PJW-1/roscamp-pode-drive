"""가짜 ssh의 몸통. 진짜 ssh처럼 PC의 Ctrl+C는 로봇에서 도는 명령에 닿지 않고, 끊기면 출력만 바로 닫힌다(명령은 계속 돈다)"""
import os
import signal
import subprocess
import sys
import threading

signal.signal(signal.SIGINT, signal.SIG_DFL)  # Ctrl+C면 조용히 바로 끝난다
p = subprocess.Popen(["bash", "-c", sys.argv[1]], stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True)


def copy(src, dst):
    while d := os.read(src.fileno(), 65536):
        while d:
            d = d[os.write(dst, d):]


jobs = [threading.Thread(target=copy, args=a, daemon=True) for a in ((p.stdout, 1), (p.stderr, 2))]
for j in jobs:
    j.start()
for j in jobs:
    j.join()
sys.exit(p.wait())
