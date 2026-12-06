import json
P = r"C:/Users/pjw/AppData/Local/Temp/claude/95f025f67f393570/ed85ca25-6e98-4e0c-9dea-520ff81b1351/scratchpad/w6/g9b1_judge/s1.jsonl"
for l in open(P, encoding='utf-8'):
    f = json.loads(l)['facts']
    print("==", f['run'], 'pairmin', {k: round(v * 1000, 1) for k, v in f['pair_min_gap'].items()},
          'pc', f['pair_contacts'], 'solid', f['solid_contacts'], 'parked_moved', f['parked_moved_m'],
          'lap', f['lap_start'], f['lap_done'], 'kind', f['episodes_by_kind'])
    for p in f['passes']:
        if p['min_body_gap'] is not None and p['min_body_gap'] < 0.12:
            print('  pass', p['transport'], round(p['start'], 1), round(p['end'], 1), 'tc', round(p['closest_t'], 2),
                  'gap', round(p['min_body_gap'] * 1000, 1), p['class'])
    for e in f['episodes']:
        mg = e['min_body_gap']
        print('  ep', round(e['start'], 1), e['resume'] and round(e['resume'], 1), e['kind'], e['transports'],
              e['path'], 'lead', e['lead'] and round(e['lead'], 2), 'rd', e['resume_delay'] and round(e['resume_delay'], 2),
              'gap', mg and round(mg * 1000, 1), e['class'], '|', e['first_detail'][:80])
