"""관리자 스토리보드 생성. usage: python3 admin_build.py [out.drawio] [--fresh]

2 · 3 · 4번 탭은 draw.io에서 손으로 고친 배치(화살표 경로 등)가 있다 (설계 9절 v1.3 "만드는 법").
그래서 기본으로 out 파일이 이미 있으면 그 탭들의 <diagram>은 기존 파일에서 그대로 가져오고
버전 라벨을 VER로, 글자에 TERMS 용어 바꿈을 걸고, '5회차 구현과 다른 점' 노트를 오른쪽에 붙인다. 장면 명세(admin_scenes.py)로 다시 그리려면 --fresh.
"""
import os
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from admin_scenes import IMPL5_TITLE, TABS  # noqa: E402
from admin_screen import screen  # noqa: E402
from sb_core import build_tab, write  # noqa: E402

OUT = os.path.join(HERE, '..', 'diagrams', '관리자_스토리보드.drawio')
VER = 'v1.5 · 2026-12-08'
HAND_EDITED = ('2.', '3.', '4.')  # 탭 이름 앞부분
# 손 배치 탭에도 장면 명세와 같은 용어 바꿈을 건다 (v1.5, 5회차 용어). 차례대로 바꿈.
TERMS = (('⏸ 서비스 일시 정지', '⏸ 서비스 정지'), ('▶ 재시작', '▶ 작업 시작'), ('서비스 일시 정지', '서비스 정지'),
         ('팔 재개', '복구'), ('[재시작]', '[작업 시작]'), ('재시작', '작업 시작'))


def fix_terms(s):
    for a, b in TERMS:
        s = s.replace(a, b)
    return s


def add_impl_note(keep, fresh):
    """새로 그린 탭의 '5회차 구현과 다른 점' 노트를 손 배치 탭 오른쪽 위에 붙인다 (이미 있으면 바꿈)."""
    root = keep.find('mxGraphModel/root')
    for c in list(root):
        if c.get('value', '').startswith(f'<b>{IMPL5_TITLE}'):
            root.remove(c)
    src = [c for c in fresh.iter('mxCell') if c.get('value', '').startswith(f'<b>{IMPL5_TITLE}')]
    if not src:
        return
    right = 0
    for c in root.iter('mxCell'):
        g = c.find('mxGeometry')
        if c.get('vertex') == '1' and g is not None and float(g.get('y', 0)) >= 100:  # 제목 · 부제 줄 빼고
            right = max(right, float(g.get('x', 0)) + float(g.get('width', 0)))
    y = 100
    for i, c in enumerate(src):
        n = ET.fromstring(ET.tostring(c))
        n.set('id', f'impl5-{i}')
        g = n.find('mxGeometry')
        g.set('x', str(int(right + 60)))
        g.set('y', str(y))
        y += int(float(g.get('height'))) + 20
        root.append(n)
    m = keep.find('mxGraphModel')
    m.set('pageWidth', str(max(int(m.get('pageWidth', 1600)), int(right + 60 + 540 + 60))))


def tidy_points(d):
    """화살표 꺾는 점 좌표를 정수로 (draw.io가 저장한 모양과 같게: 1570.0 → 1570)."""
    for p in d.iter('mxPoint'):
        for k in ('x', 'y'):
            v = p.get(k)
            if v is not None and float(v) == int(float(v)):
                p.set(k, str(int(float(v))))
    return d


def splice(old_path, tabs):
    """손으로 고친 탭은 기존 파일의 것을 쓰고 버전 라벨만 바꾼다."""
    old = {d.get('name'): d for d in ET.parse(old_path).getroot().findall('diagram')}
    out = []
    for d in tabs:
        name = d.get('name')
        if name.startswith(HAND_EDITED) and name in old:
            keep = old[name]
            for c in keep.iter('mxCell'):
                if c.get('id') == 'version-label':
                    c.set('value', VER)
                elif c.get('value'):
                    c.set('value', fix_terms(c.get('value')))
            add_impl_note(keep, d)
            print('kept from existing file:', name)
            out.append(keep)
        else:
            out.append(d)
    return out


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    path = args[0] if args else OUT
    tabs = [tidy_points(build_tab(s, VER, screen)) for s in TABS]
    if '--fresh' not in sys.argv and os.path.exists(path):
        tabs = splice(path, tabs)
    write(path, tabs)
    print('written', len(tabs), 'tabs')
