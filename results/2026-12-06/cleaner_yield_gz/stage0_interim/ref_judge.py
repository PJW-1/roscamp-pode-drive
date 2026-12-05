# 참고값만: 판 수 기준(fleet8 4판)을 3판으로 낮춰 같은 규칙을 돌린다. 판정이 아니다(CRITERIA 2절 그대로면 판정 못 함)
import sys, json
sys.path.insert(0, "/mnt/c/Users/pjw/ros2camp/wt/w6-yieldgz/results/2026-12-06/cleaner_yield_gz/scripts")
import g9b_judge as j
j.NEED = {"fleet8": 3, "p3park": 2}
rows = [json.loads(l) for l in open(sys.argv[1], encoding="utf-8") if l.strip()]
runs = [r["facts"] for r in rows if not r["discard"] and r["facts"]["scene"] == "fleet8"]
out = []
v = j.judge_scene("fleet8", [f for f in runs if f["cell"] == "stage0"], [f for f in runs if f["cell"] == "baseline"], out)
print("\n".join(out)); print("참고 결과(판정 아님):", v)
