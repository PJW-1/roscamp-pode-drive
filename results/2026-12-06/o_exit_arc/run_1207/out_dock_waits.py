import csv, sys, pathlib, statistics as st
base = pathlib.Path(sys.argv[1])
for run in sorted(p for p in base.iterdir() if p.is_dir()):
    rows = list(csv.DictReader(open(run / 'events.csv', encoding='utf-8')))
    waits = []
    codes = {}
    for i, r in enumerate(rows):
        codes[r['code']] = codes.get(r['code'], 0) + 1
        if r['code'] == 'BASE_END_WAIT':
            t0 = float(r['time_s'])
            for r2 in rows[i + 1:]:
                if r2['source'] == r['source'] and r2['code'] == 'ZONE_GRANTED':
                    waits.append((r['source'], r['detail'][:12], round(float(r2['time_s']) - t0, 1), r2['detail']))
                    break
    grants = [r for r in rows if r['code'] == 'ZONE_GRANTED' and 'OUT_DOCK' in r['detail']]
    ws = [w[2] for w in waits]
    print(run.name, 'BASE_END_WAIT', len(waits), 'sum_s', round(sum(ws), 1), 'max', max(ws) if ws else 0,
          'ZONE_WAIT', codes.get('ZONE_WAIT', 0), 'LOCAL_YIELD', codes.get('LOCAL_YIELD', 0),
          'OUT_DOCK grants', len(grants), 'LANE_DIRECTION_SET', codes.get('LANE_DIRECTION_SET', 0),
          'RETREAT_DONE', codes.get('RETREAT_DONE', 0))
    for w in waits:
        print('    ', w)
