#!/usr/bin/env python3
"""관제 코어가 한 입력에 오래 잡힌 때: stall.py <fleet_record.jsonl>...
기록의 입력을 ROS 없이 다시 넣어(tools/replay.py) 걸린 시간을 재고, 가장 오래 걸린 입력을 프로파일한다.
재생이 기록과 똑같은 명령 · 사건을 냈는지도 본다(다르면 그 줄을 적는다). 시간은 이 PC에서 잰 값이다."""
import cProfile
import io
import pstats
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / "tools"))
import replay as rp  # noqa: E402


def play(path, profile_at=()):
    lines, (head, *rest), _ = rp._read(path)
    now, took, stats = [0.0], [], {}
    core = rp.start_core(head, lambda: now[0])
    core.record_to(lambda line: None)
    for number, entry in enumerate(rest):
        if "in" not in entry:
            continue
        now[0], args = entry["t"], rp._arguments(entry)
        prof = cProfile.Profile() if number in profile_at else None
        t0 = time.perf_counter()
        (prof.runcall if prof else lambda f, *a: f(*a))(getattr(core, entry["in"]), *args)
        took.append((time.perf_counter() - t0, number, entry["t"], entry["in"]))
        if prof:
            stats[number] = prof
    same = rp.replay(path)  # 길이가 다르거나 기록할 수 없던 입력까지 정식 도구로 본다
    differs = 0 if same.compared and same.same and not same.uncompared else same.line or len(lines) + 1
    return rest, took, stats, differs


for name in sys.argv[1:]:
    rest, took, _, differs = play(name)
    slow = sorted(took, reverse=True)[:4]
    print(f"== {name}: 입력 {len(took)}개, 재생이 기록과 {'같음' if not differs else f'{differs}째 줄부터 다름'}")
    print("  0.1 s 넘게 걸린 입력", sum(t > 0.1 for t, *_ in took), "· 0.5 s 넘게", sum(t > 0.5 for t, *_ in took))
    for t, number, at, what in slow:
        near = [e for e in rest[number:number + 60] if e.get("out") == "EventOut" and e["t"] == at]
        print(f"  {at:.1f} s {what}: {t:.2f} s | " + " ; ".join(f"{e['robot']} {e['code']} {e['detail'][:80]}" for e in near[:5]))
    _, _, stats, _ = play(name, {slow[0][1]})
    text = io.StringIO()
    pstats.Stats(stats[slow[0][1]], stream=text).sort_stats("cumulative").print_stats(26)
    print("\n".join("    " + line[:150] for line in text.getvalue().splitlines()[4:] if line.strip()))
