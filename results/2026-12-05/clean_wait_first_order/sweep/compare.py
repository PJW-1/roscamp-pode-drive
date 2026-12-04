import json, sys
d = sys.argv[1]
a = json.load(open(d + '/main.json', encoding='utf-8'))
b = json.load(open(d + '/branch.json', encoding='utf-8'))
print(len(a['runs']), len(b['runs']))
print(list(a['runs'][0].keys()))
diff = 0
for x, y in zip(a['runs'], b['runs']):
    ks = [k for k in x if x[k] != y.get(k)]
    if ks:
        diff += 1
        print(ks, x.get('name'), x.get('seed'))
print('diff runs', diff, 'rows equal', a['rows'] == b['rows'])
