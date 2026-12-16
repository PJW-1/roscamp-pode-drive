# 도킹 노드 로그에서 도킹마다 받은 시각 · 결과 · 걸린 시간 · 단계별 시간을 뽑는다
import re, sys
acc, rows, phases = {}, [], {}
for line in open(sys.argv[1], errors="replace"):
    m = re.search(r"\[(\d+\.\d+)\] \[(pode\d)\.dock_server\]: (.*)", line)
    if not m:
        continue
    t, r, msg = float(m.group(1)), m.group(2), m.group(3).replace("\x1b[0m", "")
    if msg.startswith("DOCK goal accepted"):
        acc[r] = (t, re.search(r"dock_id=(\S+)", msg).group(1)); phases[r] = []
    elif msg.startswith("DOCK phase="):
        phases.setdefault(r, []).append((t, re.search(r"phase=(\S+)", msg).group(1)))
    elif msg.startswith(("DOCK_OK", "DOCK_FAIL")) and r in acc:
        t0, dock = acc.pop(r)
        ph = phases.get(r, [])
        steps = " ".join(f"{p}:{(ph[i + 1][0] if i + 1 < len(ph) else t) - pt:.1f}" for i, (pt, p) in enumerate(ph))
        rows.append(f"{r} {dock} {msg.split()[0]} {t - t0:.1f} s | {msg.split(' ', 3)[-1][:120]} | {steps}")
for r, (t0, dock) in acc.items():
    rows.append(f"{r} {dock} 진행 중 (받음 뒤 phase {phases.get(r, [])[-1][1] if phases.get(r) else '-'})")
print("\n".join(rows))
