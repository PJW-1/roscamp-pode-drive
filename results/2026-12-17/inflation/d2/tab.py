#!/usr/bin/env python3
"""표본 표를 만든다.  쓰기: tab.py <pkl 폴더> <출력 npz>"""
import glob
import os
import sys

import numpy as np

from legs import Bag

src, out = sys.argv[1:3]
rows = []
for f in sorted(glob.glob(os.path.join(src, '*_pode*.pkl'))):
    name = os.path.basename(f)[:-4]
    b = Bag(f)
    s = [dict(r, bag=name, grp=name.rsplit('_', 1)[0]) for r in b.samples()]
    print(name, '구간', [(g, round(e - a, 1)) for a, e, g in b.legs()], '표본', len(s),
          '남음', sum(r['keep'] for r in s))
    rows += s
np.savez(out, **{k: np.array([r[k] for r in rows]) for k in rows[0]})
