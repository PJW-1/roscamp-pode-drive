"""청소 혼자 판의 관제 기록(fleet_<TAG>.jsonl)을 결과 표 한 줄과 사건 시간표로 정리한다.

    python3 results/2026-12-03/cleaner_solo/summarize.py runs/fleet_1203_clean_r1.jsonl [...]
"""
import datetime
import json
import re
import sys

KEEP = ("CLEAN_LAP_START", "CLEAN_LINE_DEFERRED", "CLEAN_DETOUR", "CLEAN_DETOUR_FAILED", "CLEAN_GAP",
        "CLEAN_STUCK", "CLEAN_HOME", "CLEAN_LAP_DONE", "CLEAN_LAPS_END", "GOAL_RETRY", "ROBOT_ISOLATED")


def ts(t):
    return datetime.datetime.fromtimestamp(t).strftime("%H:%M:%S.%f")[:-3]


def summarize(path):
    rows = [json.loads(line) for line in open(path, encoding="utf-8") if line.strip()]
    rows = [r for r in rows if "t" in r]
    mode, state, stop_at = None, None, None
    count = {}
    blocked, cancels, lap_done, laps_end, lap_start = 0, [], None, None, None
    print(f"== {path}")
    for r in rows:
        t = r["t"]
        if r.get("in") == "on_order_board":
            if r["args"][0] != mode:
                mode = r["args"][0]
                stop_at = t if mode == "STOP" else None
                print(ts(t), "board", mode)
        elif r.get("in") == "on_robot_state":
            s = r["args"][4]
            if s != state:
                if s == "BLOCKED":
                    blocked += 1
                    print(ts(t), "robot BLOCKED")
                state = s
        elif r.get("out") == "CancelCmd":
            late = f"{(t - stop_at) * 1000:.0f} ms after STOP" if stop_at else "not after STOP"
            cancels.append(late)
            print(ts(t), "cancel goal", r.get("goal_id"), late)
        elif r.get("out") == "EventOut":
            code = r["code"]
            count[code] = count.get(code, 0) + 1
            if code in KEEP:
                print(ts(t), code, r["detail"][:160])
            if code == "CLEAN_LAP_START" and lap_start is None:
                lap_start = t
            if code == "CLEAN_LAP_DONE":
                lap_done = r["detail"]
            if code == "CLEAN_LAPS_END":
                laps_end = t
    m = re.search(r"in ([\d.]+) s: (\d+)/(\d+) lines, (\d+) deferrals, skipped (\[[^\]]*\]), (\d+) gaps, "
                  r"covered ([\d.]+) of the clean grid, (.*)$", lap_done or "")
    print("-- 결과")
    if m:
        print(f"끝난 줄 {m.group(2)}/{m.group(3)}, 포기한 줄 {m.group(5)}, 미룸 {m.group(4)}, 빈틈 {m.group(6)}, "
              f"덮은 비율 {m.group(7)}, 바퀴 시간 {m.group(1)} s, 끝 자리: {m.group(8)}")
    else:
        print("CLEAN_LAP_DONE 없음(바퀴가 끝나지 않음)")
    print(f"BLOCKED {blocked}, 우회 {count.get('CLEAN_DETOUR', 0)}, 우회 실패 {count.get('CLEAN_DETOUR_FAILED', 0)}, "
          f"줄 미룸 {count.get('CLEAN_LINE_DEFERRED', 0)}, CLEAN_STUCK {count.get('CLEAN_STUCK', 0)}, "
          f"goal 다시 {count.get('GOAL_RETRY', 0)}, 거둠 {len(cancels)}")
    if lap_start and laps_end:
        print(f"첫 바퀴 시작 → 집에 섬(CLEAN_LAPS_END) {laps_end - lap_start:.1f} s (STOP 시간 포함)")
    print()


if __name__ == "__main__":
    for p in sys.argv[1:]:
        summarize(p)
