# 로봇 CPU 기록(cpu_log.py csv)에서 관제 판 구간의 보드 · Nav2 컨테이너 · pode_fsm 통계를 낸다
# 사용: python3 cpu_stats.py <mtimes.txt> <t_start> <t_end>   (t는 벽시계 초)
import csv, statistics, sys, collections
def p95(v):
    v = sorted(v); return v[min(len(v) - 1, int(round(0.95 * (len(v) - 1))))] if v else float("nan")
t0, t1 = float(sys.argv[2]), float(sys.argv[3])
for line in open(sys.argv[1]):
    name, mtime = line.split()
    rows = list(csv.DictReader(open(f"{name}.csv")))
    last = max(float(r["t_s"]) for r in rows)
    base = float(mtime) - last          # 마지막 줄 = 파일을 마지막으로 쓴 때
    board, temp, thr = [], [], collections.Counter()
    cont, fsm = collections.defaultdict(float), collections.defaultdict(float)
    for r in rows:
        t = base + float(r["t_s"])
        if not (t0 <= t <= t1):
            continue
        if r["kind"] == "board":
            board.append(float(r["cpu_pct"])); temp.append(float(r["temp_c"])); thr[r["throttled"]] += 1
        elif r["kind"] == "proc" and r["name"].startswith("component_con"):
            cont[r["t_s"]] += float(r["cpu_pct"])
        elif r["kind"] == "proc" and r["name"].startswith("pode_fsm"):
            fsm[r["t_s"]] += float(r["cpu_pct"])
    c = list(cont.values()); f = list(fsm.values())
    if not board:
        print(f"{name}: 판 구간 기록 없음"); continue
    print(f"{name}: n={len(board)} s | 보드 평균 {statistics.mean(board):.1f} p95 {p95(board):.1f} | "
          f"컨테이너 평균 {statistics.mean(c) if c else float('nan'):.1f} p95 {p95(c):.1f} 최대 {max(c) if c else float('nan'):.1f} 100% 넘은 초 {sum(x > 100 for x in c)}/{len(c)} | "
          f"pode_fsm 평균 {statistics.mean(f) if f else float('nan'):.1f} p95 {p95(f):.1f} | 온도 평균 {statistics.mean(temp):.1f} 최대 {max(temp):.1f} | throttled {dict(thr)}")
