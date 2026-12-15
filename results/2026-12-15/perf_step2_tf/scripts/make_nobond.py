"""임시 키트 사본에서 Nav2 bond를 끈다(재기 전용, 배포 파일은 건드리지 않는다).
  make_nobond.py <kit_nobond 폴더>
"""
import sys
from pathlib import Path


def swap(path, old, new):
    text = path.read_text(encoding="utf-8")
    assert text.count(old) == 1, f"{path}: {old!r} {text.count(old)}번"
    path.write_text(text.replace(old, new), encoding="utf-8")


kit = Path(sys.argv[1])
nav2 = kit / "navlaunch" / "nav2.launch.py"
swap(nav2, '"node_names": nodes}', '"node_names": nodes, "bond_timeout": 0.0}')
swap(nav2, """        return [ComposableNode(package=package, plugin=plugin, name=name,
                               parameters=[params, *extra], remappings=TF_REMAPS,""",
     """        return [ComposableNode(package=package, plugin=plugin, name=name,
                               parameters=[params, *extra, {"bond_heartbeat_period": 0.0}],
                               remappings=TF_REMAPS,""")
swap(kit / "real_pode.launch.py", 'str(nav / "launch" / "nav2.launch.py")',
     'str(HERE / "navlaunch" / "nav2.launch.py")')
print("bond 끔 사본 만듦")
