"""판정기를 그대로 쓰되, 물체 놓인 시각을 '첫 Gazebo 모델 기록'으로 바꿔 다시 본다(place 응답이 늦게 true가 된 판 확인용, 판정 파일은 건드리지 않음)."""
import json, sys
from pathlib import Path
kit = Path(sys.argv[1]); sys.path.insert(0, str(kit))
import ca_judge as cj
orig = cj.object_state
def first_model(mover, obj, single):
    placed, pose, err = orig(mover, obj, single)
    ms = [r["t"] for r in mover if r.get("ev") == "model" and r.get("name") == obj.name]
    return (min(ms) if ms else placed), pose, err
cj.object_state = first_model
for run in sys.argv[2:]:
    d = Path(run).expanduser(); scene = cj.cs.parse_run(d.name)[0]
    f = cj.load(d, scene); j = cj.judge(f)
    o = f["objects"][0]
    print(d.name, j["verdict"], json.dumps(j["items"]), "placed", o["placed"], "min_gap", round(o["min_gap"], 4) if o["min_gap"] is not None else None,
          "first_contact", o["first_contact"], "stop", o["stop"])
