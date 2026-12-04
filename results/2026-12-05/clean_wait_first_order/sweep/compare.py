"""main.json과 branch.json의 판(runs)과 표(rows)가 같은지 본다. 끝 코드 0 = 같음."""
import json
import sys

d = sys.argv[1]
a = json.load(open(d + '/main.json', encoding='utf-8'))
b = json.load(open(d + '/branch.json', encoding='utf-8'))
print('runs', len(a['runs']), len(b['runs']))
diff = 0
if len(a['runs']) != len(b['runs']):
    diff += abs(len(a['runs']) - len(b['runs']))
    print('run count differs')
for x, y in zip(a['runs'], b['runs']):
    ks = sorted(k for k in set(x) | set(y) if x.get(k, '<없음>') != y.get(k, '<없음>'))
    if ks:
        diff += 1
        print(ks, x.get('condition'), x.get('layout'), x.get('seed'))
rows = a['rows'] == b['rows']
print('diff runs', diff, 'rows equal', rows)
sys.exit(0 if diff == 0 and rows else 1)
