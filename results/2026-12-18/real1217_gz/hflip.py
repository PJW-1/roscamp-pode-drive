#!/usr/bin/env python3
"""보냈다 세웠다(H)의 까닭: hflip.py <fleet_record.jsonl>...
청소 로봇이 "X closes in"으로 선 바로 다음 차례에 다시 줄을 보낸 것(뒤집힘)을 센다. 차례마다 X의 새 자세가
그 차례 앞에 들어왔는지도 본다. 그리고 관제 입력을 ROS 없이 다시 넣어(tools/replay.py) 두 가지로 센다.
  기록: 판에서 실제로 낸 것
  그대로: 고치지 않은 코드로 다시 넣은 것(기록과 같아야 한다)
  새 자세만: 상대의 자세가 새로 오지 않은 차례에는 다가옴을 그 전 자세와 견준다(분석용으로만 감쌈, 코드는 그대로)
다시 넣기는 입력을 기록대로 넣으므로, 낸 명령이 기록과 달라진 뒤의 셈은 어림이다. 시각은 시뮬 시간."""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "tools"))
import replay as rp  # noqa: E402
from fleet_core.traffic.zone.cleaning import Cleaning  # noqa: E402

CLEANER = "pode3"
EPISODE_S = 1.0  # 뒤집힘 사이가 이만큼 안이면 한 번의 되풀이로 묶는다


def flips(entries):
    """(뒤집힘 목록, 'closes in' 멈춤 수, 그때 상대 자세가 새로 온 수)."""
    ticks = []
    pose_t, closing, closing_fresh = {}, 0, 0
    current = None
    for e in entries:
        if e.get("in") == "on_robot_state":
            pose_t[e["args"][0]] = e["t"]
        elif e.get("in") == "tick":
            prev = ticks[-1]["t"] if ticks else -1.0
            current = {"t": e["t"], "stop": None, "sent": False,
                       "fresh": {r: t > prev for r, t in pose_t.items()}}
            ticks.append(current)
        elif "in" in e:
            current = None  # 다른 입력이 낸 것은 차례에 넣지 않는다
        elif current is not None and e.get("out") == "EventOut" and e.get("robot") == CLEANER:
            if e["code"] == "CLEAN_YIELD" and "closes in" in e["detail"]:
                current["stop"] = e["detail"].split(":")[0].replace("stops for ", "").strip()
            elif e["code"] == "CLEAN_SENT":
                current["sent"] = True
    out = []
    for a, b in zip(ticks, ticks[1:]):
        if a["stop"]:
            closing += 1
            closing_fresh += a["fresh"].get(a["stop"], False)
            if b["sent"]:
                out.append((a["t"], a["stop"], a["fresh"].get(a["stop"], False), b["fresh"].get(a["stop"], False)))
    return out, closing, closing_fresh


def episodes(found):
    groups = []
    for f in found:
        if groups and f[0] - groups[-1][-1][0] <= EPISODE_S:
            groups[-1].append(f)
        else:
            groups.append([f])
    return groups


def fresh_only():
    """상대 자세가 그대로인 차례에는 gaps_seen을 그 전 자세로 돌려 놓고 본다(분석용 감쌈)."""
    plain, seen_before = Cleaning._clean_meeting, {}

    def meeting(self, m, job):
        for other in self._robots.values():
            if other is m:
                continue
            key, spot = (m.name, other.name), (other.x, other.y)
            seen = job.gaps_seen.get(other.name)
            if seen is not None and seen[1] != spot:
                seen_before[key] = seen
            elif seen is not None and key in seen_before:
                job.gaps_seen[other.name] = seen_before[key]
        return plain(self, m, job)
    return meeting


def play(path, patch=None):
    lines, (head, *rest), _ = rp._read(path)
    now, written = [0.0], []
    old = Cleaning._clean_meeting
    if patch:
        Cleaning._clean_meeting = patch
    try:
        core = rp.start_core(head, lambda: now[0])
        core.record_to(written.append)
        stopped = ""
        for entry in rest:
            if "in" not in entry:
                continue
            now[0] = entry["t"]
            try:
                getattr(core, entry["in"])(*rp._arguments(entry))
            except Exception as error:  # 기록과 달라진 뒤 입력이 맞지 않을 수 있다
                stopped = f"{entry['t']:.1f} s {entry['in']}: {type(error).__name__} {error}"[:160]
                break
    finally:
        Cleaning._clean_meeting = old
    return [json.loads(x) for x in written[1:]], stopped


def show(label, entries, stopped=""):
    found, closing, closing_fresh = flips(entries)
    groups = episodes(found)
    big = [g for g in groups if len(g) >= 2]
    print(f"  {label}: 'closes in' 멈춤 {closing}번(그 차례에 상대 새 자세 {closing_fresh}), "
          f"바로 다음 차례에 다시 보냄 {len(found)}번(그 차례에 상대 새 자세 없음 "
          f"{sum(not f[3] for f in found)}), 1 s 안 2번 넘는 되풀이 {len(big)}번"
          + (f" | 다시 넣기 멈춤: {stopped}" if stopped else ""))
    for g in big:
        print(f"    {g[0][0]:.1f} ~ {g[-1][0]:.1f} s, {g[0][1]}, {len(g)}번")


for name in sys.argv[1:]:
    print(f"== {name}")
    _, (_, *rest), _ = rp._read(name)
    show("기록", rest)
    show("그대로", *play(name))
    show("새 자세만", *play(name, fresh_only()))
