import json, math, statistics as st
P = r"C:/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w6/g9b1_judge/s1.jsonl"
F = {}
for l in open(P, encoding='utf-8'):
    f = json.loads(l)['facts']
    F[f['run']] = f
b = [F[f'fleet8_baseline_{i}']['coverage_truth'] for i in range(1, 6)]
s = [F[f'fleet8_stage1_{i}']['coverage_truth'] for i in range(1, 6)]
d = st.mean(s) - st.mean(b)
se2 = 2 * math.sqrt(st.variance(s) / 5 + st.variance(b) / 5)
print('W1 diff', d, '2SE', se2)
s3 = [F[f'fleet8_stage1_{i}']['coverage_truth'] for i in (2, 4, 5)]
print('stage1 without 1,3', st.mean(s3))
# line lengths from p3park? use line coords known
lines = [(0.1375, 0.3125, 0.5875, 0.3125), (0.5875, 0.4125, 0.1375, 0.4125), (0.1375, 0.4875, 0.6125, 0.4875),
         (0.6375, 0.5875, 0.1375, 0.5875), (0.1375, 0.6625, 0.5875, 0.6625), (0.6625, 0.6375, 1.1625, 0.6375),
         (1.1625, 0.6375, 1.6625, 0.6375), (1.6625, 0.5375, 1.1625, 0.5375), (1.1625, 0.5375, 0.6625, 0.5375),
         (1.2625, 0.2375, 1.8625, 0.2375), (1.8625, 0.2875, 1.6625, 0.2875), (1.8625, 0.1375, 1.2875, 0.1375),
         (1.2875, 0.1375, 0.6875, 0.1375), (0.6625, 0.2375, 1.2625, 0.2375)]
L = [math.dist(l[:2], l[2:]) for l in lines]
tot = sum(L)
print('total length', tot, 'line11 weight', L[11] / tot, 'line10', L[10] / tot)
for r in ['fleet8_stage1_1', 'fleet8_stage1_3', 'fleet8_stage1_5']:
    lc = F[r]['line_coverage']
    bl = st.mean(F[f'fleet8_baseline_{i}']['line_coverage']['11'] for i in range(1, 6))
    print(r, 'line11 loss vs baseline mean', (bl - lc['11']) * L[11] / tot)
# per-line mean diff
for k in range(14):
    mb = st.mean(F[f'fleet8_baseline_{i}']['line_coverage'][str(k)] for i in range(1, 6))
    ms = st.mean(F[f'fleet8_stage1_{i}']['line_coverage'][str(k)] for i in range(1, 6))
    print(k, round(mb, 3), round(ms, 3), 'contrib', round((ms - mb) * L[k] / tot, 4))
for sc, n in (('p3park', 3),):
    for c in ('baseline', 'stage1'):
        rs = [F[f'{sc}_{c}_{i}'] for i in range(1, n + 1)]
        print(c, 'lap', [round(r['lap_time'], 1) for r in rs], 'stopped s', [round(r['stopped_ratio'] * r['lap_time'], 1) for r in rs])
for i in range(1, 4):
    e = F[f'p3park_baseline_{i}']['episodes'][0]
    print('p3 base ep', e['start'], e['resume'], e['stopped_s'])
