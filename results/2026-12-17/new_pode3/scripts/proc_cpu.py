"""로봇에서 stdin으로 받아 돈다: 앞뒤 두 번만 /proc을 읽어 프로세스별 CPU를 낸다(한 코어 = 100 %).  python3 - 초"""
import glob, os, subprocess, sys, time

HZ = os.sysconf("SC_CLK_TCK")


def snap():
    board = list(map(int, open("/proc/stat").readline().split()[1:]))
    procs = {}
    for p in glob.glob("/proc/[0-9]*"):
        try:
            s = open(p + "/stat").read().rsplit(")", 1)[1].split()
            cmd = open(p + "/cmdline").read().replace("\0", " ").strip()
        except OSError:
            continue
        procs[p] = (int(s[11]) + int(s[12]), cmd)
    return time.monotonic(), board, procs


def name(cmd):
    words = [w for w in cmd.split() if "/" in w or w.endswith(".py")] or cmd.split() or ["kernel"]
    skip = ("python3", "bash", "sh")
    for w in words:
        base = w.rsplit("/", 1)[-1]
        if base not in skip and not w.startswith("-"):
            return base
    return words[0]


def vc(*a):
    return subprocess.run(["vcgencmd", *a], capture_output=True, text=True).stdout.strip()


seconds = float(sys.argv[1])
t0, b0, p0 = snap()
temps = []
while time.monotonic() - t0 < seconds:
    temps.append(int(open("/sys/class/thermal/thermal_zone0/temp").read()) / 1000)
    time.sleep(5)
t1, b1, p1 = snap()
d = [y - x for x, y in zip(b0, b1)]
print(f"board {100 * (1 - (d[3] + d[4]) / sum(d[:8])):.1f} %  temp {min(temps):.1f}~{max(temps):.1f} C  "
      f"{vc('get_throttled')}  {vc('measure_clock', 'arm')}  load {open('/proc/loadavg').read().split()[0]}  ({t1 - t0:.0f} s)")
total = {}
for k, (ticks, cmd) in p1.items():
    used = 100 * (ticks - p0.get(k, (ticks, ""))[0]) / HZ / (t1 - t0)
    if used > 0.15:
        total[name(cmd)] = total.get(name(cmd), 0) + used
for k, v in sorted(total.items(), key=lambda x: -x[1])[:18]:
    print(f"{v:6.1f}  {k}")
