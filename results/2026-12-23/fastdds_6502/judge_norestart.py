"""다시 띄우지 않아야 하는 판 채점(criteria.md W2 · W3): judge_norestart.py <결과 폴더> <이름...>"""
import json, sys
out, good = sys.argv[1], 0
for name in sys.argv[2:]:
    o = f"{out}/{name}"; log = open(f"{o}/launch.log", errors="replace").read(); e = [json.loads(x) for x in open(f"{o}/fleet.jsonl")]
    hb = [x["t"] for x in e if x["ev"] == "heartbeat"]; end = [x for x in e if x["ev"] == "goal_end"]
    n, before, after = log.count("restarting pode_fsm"), open(f"{o}/pids.txt").read().split()[-1], open(f"{o}/fsm_after.txt").read().strip()
    ok = n == 0 and before == after; good += ok
    cut = f"{hb[1] - hb[0]:.1f} s" if len(hb) > 1 else "없음"
    print(f"{name} {'통과' if ok else '미달'} | 끊은 시간 {cut}, 다시 띄우기 {n}, 의심 {log.count('looks hung')}, HEARTBEAT_LOST로 끝난 목표"
          f" {sum(x['why'] == 'HEARTBEAT_LOST' for x in end)}, 성공한 목표 {sum(x['ok'] for x in end)}, 돈 시간 {e[-1]['t'] - e[0]['t']:.0f} s")
print(f"통과 {good}/{len(sys.argv) - 2}")
