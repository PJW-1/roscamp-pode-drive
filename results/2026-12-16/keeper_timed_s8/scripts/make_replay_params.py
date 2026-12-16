# ---- 재생용 Nav2 params: 실물 키트와 같은 순서로 덧붙인다:  make_replay_params.py <저장소> <aisle 0|1> <out.yaml> ----
import sys
from pathlib import Path

import yaml

repo, aisle, out = Path(sys.argv[1]), sys.argv[2] == "1", sys.argv[3]
sys.path.insert(0, str(repo / "pode/pode_nav_config/launch"))
from pode_nav_params import merge, with_aisle_first, with_avoidance, with_peers  # noqa: E402

params = repo / "pode/pode_nav_config/params"
data = yaml.safe_load((params / "nav2_params.yaml").read_text())
avoidance = yaml.safe_load((repo / "pode/pode_avoidance/params/avoidance.yaml").read_text())
with_avoidance(data, avoidance)
merge(data, yaml.safe_load((params / "keepout.yaml").read_text()))
with_peers(data, avoidance)
if aisle:
    with_aisle_first(data)
maps = repo / "tools/real_pode/maps"
data["map_server"].setdefault("ros__parameters", {})["yaml_filename"] = str(maps / "arena_v7_a1.yaml")
data["keepout_mask_server"]["ros__parameters"]["yaml_filename"] = str(maps / "arena_v7_keepout.yaml")
nodes = ("map_server", "keepout_mask_server", "costmap_filter_info_server", "planner_server", "global_costmap")
data = {k: data[k] for k in nodes}
text = yaml.safe_dump({"pode3": data}, sort_keys=False, allow_unicode=True).replace("<robot_namespace>", "/pode3")
Path(out).write_text(text)
