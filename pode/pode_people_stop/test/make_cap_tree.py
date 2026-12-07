# 시험용: pode_nav_params.tree_with_people_cap(launch가 쓰는 그 함수)으로 상한 표지 문을 넣은 트리를 만든다
# 사용: make_cap_tree.py <pode_nav_config/launch> <원래 트리> <출력>
import sys
from pathlib import Path

sys.path.insert(0, sys.argv[1])
from pode_nav_params import tree_with_people_cap  # noqa: E402

Path(sys.argv[3]).write_text(
    tree_with_people_cap(Path(sys.argv[2]).read_text(encoding="utf-8")), encoding="utf-8")
