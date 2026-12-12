"""cartq_judge.py JSON 줄들을 README 표 줄로 만든다(낮 다시 보기 표와 같은 칸).
사용: python cartq_table.py <라벨 접두어>=<jsonl> [...]"""
import json
import sys


def row(label, d):
    gap = " / ".join("없음" if d.get(k) is None else f"{d[k]:.4f}" for k in ("min_gap_shelf_m", "min_gap_east_shelf_m", "min_gap_wall_m"))
    leg = d.get("most_sent_leg") or ["-", 0]
    rp = d.get("retry_plan")
    retry = f"{rp['start_from_robot_m']} · {rp['length_m']}" if rp else "재시도 없음"
    amcl = "없음" if d.get("amcl_yaw_err_max_deg") is None else f"{d['amcl_yaw_err_max_deg']}°"
    end = d.get("laps_end_t") or "없음"
    return (f"| {label} | {d.get('verdict')} | {d.get('kept_count', len(d.get('kept_lines') or []))} | {gap} | {leg[0]} · {leg[1]} | {end} | {amcl} | {retry} |")


print("| 판 | 판정 | (1) kept the route 줄 | (2) 진열대 / 동쪽 진열대 / 벽 최소 틈 m | (3) 가장 많이 보낸 다리 · 수 | (4) CLEAN_LAPS_END | 기록: AMCL 방향 어긋남 최대 | 기록: 7번 줄 재시도 /plan 시작점-로봇 m · 길이 m |")
print("|---|---|---|---|---|---|---|---|")
for arg in sys.argv[1:]:
    prefix, path = arg.split("=", 1)
    lines = [json.loads(l) for l in open(path, encoding="utf-8") if l.strip()]
    labels = prefix.split(",")
    for k, d in enumerate(lines):
        print(row(labels[k] if k < len(labels) else f"{labels[-1]} {k + 1}", d))
