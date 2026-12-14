"""관제 기록에서 O 출발마다: 출발 명령 뒤 15 s 안의 MoveOrderCmd · CancelCmd · 그 로봇 사건, 그리고 그 사이 state 최소 x."""
import json, sys, time, math
for path in sys.argv[1:]:
    rows = [d for d in (json.loads(l) for l in open(path)) if 't' in d]
    tag = path.split('fleet_')[-1].replace('.jsonl', '')
    docks = [(d['t'], d['robot']) for d in rows if d.get('out') == 'EventOut' and d.get('code') == 'DOCKED' and 'OUTBOUND' in str(d.get('detail'))]
    for td, rob in docks:
        # 그 도킹 뒤 첫 MoveOrderCmd = 출발 명령
        start = next((d for d in rows if d['t'] > td and d.get('out') == 'MoveOrderCmd' and d.get('robot') == rob), None)
        if not start: continue
        t0 = start['t']
        print(f'== {tag} {rob} O 출발 명령 {time.strftime("%H:%M:%S", time.localtime(t0))}')
        minx = (9, None)
        for d in rows:
            if not (t0 <= d['t'] <= t0 + 15): continue
            dt = d['t'] - t0
            if d.get('in') == 'on_robot_state' and d['args'][0] == rob:
                if d['args'][1] < minx[0]: minx = (d['args'][1], round(dt, 1), round(d['args'][2], 3))
            elif d.get('out') == 'MoveOrderCmd' and d.get('robot') == rob:
                b = d['base'][0]
                print(f'  +{dt:4.1f}s MoveOrderCmd goal {d["goal_id"]} update {d["update_id"]} stitch {d["stitch_node"]!r} base seq {b["seq_id"]} {b["mode"]} -> {b["end_node"]}'
                      + (f' 길 {[[round(v, 3) for v in p[:2]] for p in b["path"]]}' if b['path'] else '')
                      + f' | horizon {[h["end_node"] for h in d.get("horizon", [])]}')
            elif d.get('out') == 'CancelCmd' and d.get('robot') == rob:
                print(f'  +{dt:4.1f}s CancelCmd goal {d["goal_id"]}')
            elif d.get('out') == 'EventOut' and d.get('robot') == rob:
                print(f'  +{dt:4.1f}s {d["code"]} {str(d.get("detail"))[:80]}')
        print(f'  state 최소 x {minx[0]:.3f} (+{minx[1]} s, y {minx[2]})')
