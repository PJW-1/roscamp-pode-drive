#!/usr/bin/env python3
"""C 판 칸마다 바뀐 조건 둘과 계획기를 남기고 가른다(README 2.2). 판 중에는 ROS를 부르지 않는다.
  watch --root AS_ROOT --until-pid PID            # run.sh가 사슬과 함께 띄운다. 파일 복사만 한다
  table --root AS_ROOT --install INSTALL          # 판 뒤: 칸 조건 표(markdown). 어긋난 칸이 있으면 끝 코드 1
- AMCL · 계획기: 시뮬 launch는 합친 Nav2 설정을 /tmp/nav2_params_sim_pode1_<launch pid>.yaml에 써서 노드에 넘긴다
  (launch_parts.py). launch pid는 칸 launch 출력(<칸>/<장면>/launch_<try>.out)의 로그 폴더 이름 끝 숫자다.
  watch는 이 파일을 $AS_ROOT/conditions/<칸>/<장면>_<pid>_nav2_params.yaml로 복사해 둔다(WSL /tmp가 사라질 수 있음).
- 바퀴: 칸 bag(<칸>/<장면>/bag)에 담은 /pode1/robot_description(run.sh BENCH_BAG_REGEX)을 판 뒤에 읽는다.
- 벤치가 쓴 launch는 그 장면 폴더의 가장 큰 try 번호다(run_bench.sh: try 1이 안 뜨면 try 2). 같은 이름으로 다시 만든
  칸은 새 폴더의 launch 출력 · bag만 보므로 앞 판의 기록이 섞이지 않는다.
- 판 중 ROS 노드를 띄우지 않으므로 사슬의 칸 앞 확인(precheck_home.sh: 도메인에 노드가 보이면 멈춤)과 겹치지 않는다.
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import conditions as c  # noqa: E402

NS = "/pode1"
TMP = Path("/tmp")
PLUGIN = {"navfn": "nav2_navfn_planner::NavfnPlanner", "smac2d": "nav2_smac_planner::SmacPlanner2D"}
TRY = re.compile(r"launch_(\d+)\.out$")


def want_plugin(cell: str) -> str | None:
    for key, plugin in PLUGIN.items():
        if f"__{key}" in cell:
            return plugin
    return None


def base_amcl(install: Path) -> dict:
    f = next((install / "pode_nav_config").rglob("nav2_params.yaml"))
    return yaml.safe_load(f.read_text(encoding="utf-8"))["amcl"]["ros__parameters"]


def launches(scene_dir: Path) -> list[tuple[int, Path]]:
    """(try 번호, launch 출력) 작은 것부터."""
    out = [(int(m.group(1)), f) for f in scene_dir.glob("launch_*.out") if (m := TRY.search(f.name))]
    return sorted(out)


def copy_name(cell: str, scene: str, pid: int) -> str:
    return f"{cell}/{scene}_{pid}_nav2_params.yaml"


def copy_params(root: Path, tmp: Path = TMP) -> list[str]:
    """돌았거나 도는 launch의 시뮬 Nav2 설정을 conditions/로 복사한다(이미 있으면 건너뜀). 복사한 이름 목록."""
    done = []
    for scene_dir in sorted(p for p in (root / "sim").glob("*/*") if p.is_dir()):
        cell, scene = scene_dir.parent.name, scene_dir.name
        for _, f in launches(scene_dir):
            pid = c.launch_pid(f.read_text(encoding="utf-8", errors="replace"))
            src = tmp / f"nav2_params_sim_pode1_{pid}.yaml"
            dst = root / "conditions" / copy_name(cell, scene, pid) if pid else None
            if dst is None or dst.exists() or not src.exists():
                continue
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(src, dst)
            done.append(str(dst.relative_to(root)))
    return done


def alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    return True


def watch(root: Path, until_pid: int) -> int:
    (root / "sim").mkdir(parents=True, exist_ok=True)
    print(f"{time.strftime('%T')} watch start", flush=True)
    while True:
        last = not alive(until_pid)
        for name in copy_params(root):
            print(f"{time.strftime('%T')} copied {name}", flush=True)
        if last:
            break
        time.sleep(10)
    print(f"{time.strftime('%T')} watch end", flush=True)
    return 0


def bag_description(bag: Path) -> str | None:
    """칸 bag에서 첫 /pode1/robot_description(ROS 그래프 없이 파일만 읽음)."""
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from std_msgs.msg import String
    except ImportError:
        return None
    if not (bag / "metadata.yaml").exists():
        return None
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=""),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[f"{NS}/robot_description"]))
    while reader.has_next():
        _, data, _ = reader.read_next()
        return deserialize_message(data, String).data
    return None


def cell_rows(root: Path, base: dict, read_desc=bag_description, tmp: Path = TMP) -> list[dict]:
    rows = []
    for cell_dir in sorted(p for p in (root / "sim").iterdir() if p.is_dir()):
        cell = cell_dir.name
        for scene_dir in sorted(p for p in cell_dir.iterdir() if p.is_dir() and launches(p)):
            row = {"cell": cell, "scene": scene_dir.name}
            try_no, f = launches(scene_dir)[-1]
            pid = c.launch_pid(f.read_text(encoding="utf-8", errors="replace"))
            row.update(try_no=try_no, pid=pid)
            params_file = root / "conditions" / copy_name(cell, scene_dir.name, pid) if pid else None
            if params_file is not None and not params_file.exists():
                params_file = tmp / f"nav2_params_sim_pode1_{pid}.yaml"
            if params_file is None or not params_file.exists():
                row["missing"] = "nav2 params file"
            else:
                row.update(c.nav_params_verdict(yaml.safe_load(params_file.read_text(encoding="utf-8")),
                                                base, want_plugin(cell)))
            desc = read_desc(scene_dir / "bag")
            if desc is None:
                row["missing"] = ", ".join(filter(None, [row.get("missing"), "robot_description in bag"]))
            else:
                ok, width, why = c.wheel_verdict(c.wheel_collisions(desc))
                row.update(wheel_ok=ok, wheel_width_m=width, wheel_why=why)
            rows.append(row)
    return rows


def table(root: Path, base: dict, read_desc=bag_description, tmp: Path = TMP) -> int:
    rows = cell_rows(root, base, read_desc, tmp)
    out = ["| 칸 | launch try · pid | 계획기 | 바퀴 실물 폭 | 바퀴 포함 폭 m | AMCL 실물 값 | 실물 블록과 다른 AMCL 키 | 못 읽은 것 |",
           "|---|---|---|---|---|---|---|---|"]
    yn = {True: "예", False: "아니오", None: ""}
    bad = []
    for r in rows:
        checks = [r.get(k) for k in ("planner_ok", "wheel_ok", "amcl_ok") if k in r]
        if any(v is False for v in checks):
            bad.append(r["cell"])
        out.append(f"| {r['cell']} | {r['try_no']} · {r['pid']} | {(r.get('planner_plugin') or '').split('::')[-1]} | "
                   f"{yn[r.get('wheel_ok')]} | {r.get('wheel_width_m', '')} | {yn[r.get('amcl_ok')]} | "
                   f"{', '.join(sorted(r.get('amcl_diff_from_real', {}))) or ('없음' if 'amcl_ok' in r else '')} | "
                   f"{r.get('missing', '')} |")
    cells = {p.name for p in (root / "sim").iterdir() if p.is_dir()}
    no_launch = sorted(cells - {r["cell"] for r in rows})
    print("\n".join(out))
    print(f"\nlaunch 기록이 없는 칸: {', '.join(no_launch) or '없음'}")
    print(f"조건이 어긋난 칸: {', '.join(sorted(set(bad))) or '없음'}")
    return 1 if bad else 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("watch", "table"))
    ap.add_argument("--root", required=True)
    ap.add_argument("--install")
    ap.add_argument("--until-pid", type=int)
    a = ap.parse_args(argv)
    root = Path(a.root).expanduser()
    if a.mode == "watch":
        return watch(root, a.until_pid)
    return table(root, base_amcl(Path(a.install).expanduser()))


if __name__ == "__main__":
    raise SystemExit(main())
