# 청소 로봇이 '남이 쥔 지점' 때문에 선 구간: 길이, 쥔 로봇의 자리 · 상태 · 하는 일, 거리
import json, sys, time, math, re, yaml
M = yaml.safe_load(open('' + __import__('os').path.dirname(__import__('os').path.abspath(__file__)) + '/../../../../pc/fleet_core/fleet_core/data/fleet_map_v7.yaml'))
nodes = {k: (v['x'], v['y']) for k, v in M['nodes'].items()}
for k, v in {'P-1': {'x': 0.12, 'y': 0.10}, 'P-2': {'x': 0.38, 'y': 0.10}, 'P-3': {'x': 0.64, 'y': 0.10}}.items():
    if isinstance(v, dict) and 'x' in v: nodes[k] = (v['x'], v['y'])
for tag in sys.argv[1:]:
    rows = [json.loads(l) for l in open(f'/home/ane/iponic_runs/transport_cleaner/fleet_{tag}.jsonl')]
    pos, doing, out = {}, {}, []
    waits = []
    for d in rows:
        t = d.get('t')
        if d.get('in') == 'on_robot_state':
            a = d['args']; pos[a[0]] = (a[1], a[2], a[4])
        if d.get('out') == 'EventOut' and d.get('robot') in ('pode1', 'pode3') and d['code'] in ('DOCKED', 'RETREAT_DONE', 'SEGMENT_DONE', 'LOCAL_YIELD', 'BLOCKED_WAIT'):
            doing[d['robot']] = f"{d['code']} {str(d.get('detail'))[:40]} @{time.strftime('%H:%M:%S', time.localtime(t))}"
        if d.get('out') == 'EventOut' and d.get('robot') == 'pode2':
            if d['code'] == 'CLEAN_LINE_WAIT' or (d['code'] == 'CLEAN_LINE_DEFERRED'):
                m = re.search(r'(\S+) is held by (\w+)', d['detail'])
                if m and d['code'] == 'CLEAN_LINE_WAIT':
                    node, who = m.groups(); c = pos['pode2']; h = pos[who]
                    waits.append([t, None, d['detail'][:40], f"{who} {h[2]} ({h[0]:.2f},{h[1]:.2f}) 청소 로봇과 {math.dist(h[:2], c[:2]):.2f} m, {node}까지 {math.dist(h[:2], nodes[node]) if node in nodes else float('nan'):.2f} m | 그 로봇이 한 마지막 일: {doing.get(who, '-')}"])
            if d['code'] in ('CLEAN_SENT', 'CLEAN_LINE_SKIPPED', 'CLEAN_LINE_DEFERRED') and waits and waits[-1][1] is None:
                waits[-1][1] = t
    end = rows[-1].get('t') or max(d.get('t', 0) for d in rows)
    print('==', tag)
    tot = 0
    for a, b, what, h in waits:
        dur = (b or end) - a; tot += dur
        print(f"  {time.strftime('%H:%M:%S', time.localtime(a))} {dur:5.1f} s 섬 | {what} | {h}")
    print(f'  합계 {tot:.0f} s')
