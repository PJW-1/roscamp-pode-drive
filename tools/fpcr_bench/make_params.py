"""재현 판용 Nav2 파라미터와 빈 지도를 만든다.

로봇 파라미터(pode_nav_config nav2_params.yaml)에 회피 파일의 FollowPathGoal을 더하고
(nav2.launch.py와 같은 합치기), 두 costmap을 정적 층 하나로 바꾼다.

  python3 make_params.py OUT_DIR NAMESPACE
"""
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

# ---- 빈 지도 크기 ----
MAP_RES = 0.025
MAP_CELLS = 240  # 6 m
MAP_ORIGIN = -3.0


def _read(path):
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def build(ns: str) -> dict:
    share = Path(get_package_share_directory("pode_nav_config"))
    sys.path.insert(0, str(share / "launch"))
    from pode_nav_params import with_avoidance  # noqa: E402

    data = _read(share / "params" / "nav2_params.yaml")
    avoid = Path(get_package_share_directory("pode_avoidance")) / "params" / "avoidance.yaml"
    with_avoidance(data, _read(avoid), False)
    # 정적 층만
    static = {"plugin": "nav2_costmap_2d::StaticLayer", "map_subscribe_transient_local": True,
              "map_topic": f"/{ns}/map"}
    for name in ("local_costmap", "global_costmap"):
        p = data[name][name]["ros__parameters"]
        for key in [k for k, v in p.items() if isinstance(v, dict) and "plugin" in v]:
            del p[key]
        p["plugins"] = ["static_layer"]
        p["static_layer"] = dict(static)
    # 위치 쪽은 띄우지 않는다
    for key in ("amcl", "map_server_fine"):
        data.pop(key, None)
    text = yaml.safe_dump(data, sort_keys=False, allow_unicode=True)
    text = text.replace("<robot_namespace>", f"/{ns}")
    return {ns: yaml.safe_load(text)}


def write_map(out: Path) -> Path:
    pgm = out / "open.pgm"
    with open(pgm, "wb") as f:
        f.write(f"P5\n{MAP_CELLS} {MAP_CELLS}\n255\n".encode())
        f.write(bytes([254]) * (MAP_CELLS * MAP_CELLS))
    meta = out / "open.yaml"
    meta.write_text(yaml.safe_dump({
        "image": pgm.name, "mode": "trinary", "resolution": MAP_RES,
        "origin": [MAP_ORIGIN, MAP_ORIGIN, 0.0], "negate": 0,
        "occupied_thresh": 0.65, "free_thresh": 0.25}), encoding="utf-8")
    return meta


def main():
    out, ns = Path(sys.argv[1]), sys.argv[2]
    out.mkdir(parents=True, exist_ok=True)
    params = build(ns)
    (out / "nav2_bench.yaml").write_text(
        yaml.safe_dump(params, sort_keys=False, allow_unicode=True), encoding="utf-8")
    write_map(out)
    print(out / "nav2_bench.yaml")


if __name__ == "__main__":
    main()
