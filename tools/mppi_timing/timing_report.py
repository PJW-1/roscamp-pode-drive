#!/usr/bin/env python3
"""TimingShim 기록에서 controller 한 주기 계산 시간을 요약하고 기준과 견준다(읽기만).

입력은 둘 중 하나 이상:
  --log  launch 로그. TimingShim이 남긴 줄을 읽는다.
         "timing_total <이름>: ..."(deactivate 때 누적)이 있으면 그것을 쓰고,
         없으면 "timing <이름>: ..."(창마다) 줄을 모은다.
  --bag  rosbag2 폴더나 .mcap. "<이름>/compute_ms"(std_msgs/Float32) 토픽의 호출별 값을 읽는다.

백분위는 nearest-rank(정렬해 ceil(p*n)번째)로 플러그인과 같다.
bag은 호출별 값이라 정확하다. 누적 줄 하나는 플러그인의 0.1 ms 칸 히스토그램 값이다.
창 줄이나 누적 구간이 여럿이면 각 부분 요약만 남아 있으므로 p50 · p95는 부분 값의 최대
(전체 값의 위 끝)를 내고 exact=no로 적는다. n과 over_slow는 합, max는 최대라 정확하다.

기준(--max-p50, --max-p95, --max-ms, --max-over-slow)은 사용자가 정해 준다. 하나라도 주면
controller마다 PASS/FAIL을 찍고, 모두 통과면 0, 하나라도 미달이면 1, 읽은 값이 없으면 2로 끝난다.

예:
  python3 tools/mppi_timing/timing_report.py --log ~/.ros/log/latest/launch.log \
      --controller FollowPathMPPI --max-p95 40 --max-over-slow 0
  python3 tools/mppi_timing/timing_report.py --bag bags/run1 --slow-ms 50 --max-p95 40
"""
import argparse
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

# "timing FollowPathMPPI: n=200 p50=12.30 ... slow_ms=50.0" (앞에 ROS 로그 머리가 붙어도 됨)
LINE_RE = re.compile(r"\b(timing|timing_total) (\S+): (n=\d+(?: \w+=[-+0-9.eE]+)*)")
KV_RE = re.compile(r"(\w+)=([-+0-9.eE]+)")


@dataclass
class Summary:
    name: str
    source: str  # bag | total | window
    n: int
    p50: float
    p95: float
    max: float
    over_slow: int
    slow_ms: float
    exact: bool = True
    parts: int = 1


def nearest_rank(p, n):
    """nearest-rank 순번(1부터). 플러그인 nearestRank와 같다."""
    if n == 0:
        return 0
    return min(max(int(math.ceil(p * n - 1e-9)), 1), n)


def summarize_samples(name, values, slow_ms, source="bag"):
    """호출별 값(ms)에서 정확한 요약."""
    vals = sorted(values)
    n = len(vals)
    if n == 0:
        return None
    return Summary(name, source, n,
                   vals[nearest_rank(0.50, n) - 1], vals[nearest_rank(0.95, n) - 1],
                   vals[-1], sum(1 for v in vals if v > slow_ms), slow_ms)


def combine(name, source, parts):
    """부분 요약 여럿을 합친다. 하나면 그대로, 여럿이면 p50 · p95는 위 끝."""
    if not parts:
        return None
    if len(parts) == 1:
        p = parts[0]
        return Summary(name, source, p["n"], p["p50"], p["p95"], p["max"], p["over_slow"],
                       p["slow_ms"])
    return Summary(name, source, sum(p["n"] for p in parts),
                   max(p["p50"] for p in parts), max(p["p95"] for p in parts),
                   max(p["max"] for p in parts), sum(p["over_slow"] for p in parts),
                   parts[-1]["slow_ms"], exact=False, parts=len(parts))


def parse_log_lines(lines):
    """로그 줄에서 {이름: {"timing": [...], "timing_total": [...]}}."""
    out = {}
    for line in lines:
        m = LINE_RE.search(line)
        if not m:
            continue
        tag, name, body = m.groups()
        kv = {k: float(v) for k, v in KV_RE.findall(body)}
        if "n" not in kv:
            continue
        rec = {"n": int(kv["n"]), "p50": kv.get("p50", 0.0), "p95": kv.get("p95", 0.0),
               "max": kv.get("max", 0.0), "over_slow": int(kv.get("over_slow", 0)),
               "slow_ms": kv.get("slow_ms", float("nan"))}
        out.setdefault(name, {"timing": [], "timing_total": []})[tag].append(rec)
    return out


def summarize_log(parsed):
    """이름마다 요약. 누적 줄이 있으면 누적, 없으면 창 줄."""
    result = []
    for name, recs in parsed.items():
        totals = [r for r in recs["timing_total"] if r["n"] > 0]
        if totals:
            # 누적은 configure 이후 계속 늘어난다. n이 줄면 다시 시작한 것이므로 앞 구간을 끝낸다
            segments = []
            for r in totals:
                if segments and r["n"] >= segments[-1]["n"]:
                    segments[-1] = r
                else:
                    segments.append(r)
            result.append(combine(name, "total", segments))
        elif recs["timing"]:
            result.append(combine(name, "window", recs["timing"]))
    return result


def read_bag_samples(bag, topic=None):
    """bag에서 {토픽: [ms, ...]}. topic이 없으면 /compute_ms로 끝나는 모든 토픽."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import Float32

    reader = rosbag2_py.SequentialReader()
    storage = "mcap" if str(bag).endswith(".mcap") else ""
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t, ty in types.items()
              if ty == "std_msgs/msg/Float32"
              and (t == topic if topic else t.endswith("/compute_ms"))]
    out = {t: [] for t in wanted}
    if not wanted:
        return out
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    while reader.has_next():
        t, raw, _ = reader.read_next()
        out[t].append(float(deserialize_message(raw, Float32).data))
    return out


def check(summary, args):
    """기준마다 (이름, 값, 기준, 통과)."""
    rows = []
    for label, value, limit in (("p50", summary.p50, args.max_p50),
                                ("p95", summary.p95, args.max_p95),
                                ("max", summary.max, args.max_ms),
                                ("over_slow", summary.over_slow, args.max_over_slow)):
        if limit is not None:
            rows.append((label, value, limit, value <= limit))
    return rows


def format_summary(s):
    return (f"{s.name} source={s.source} n={s.n} p50={s.p50:.2f} p95={s.p95:.2f} "
            f"max={s.max:.2f} over_slow={s.over_slow} slow_ms={s.slow_ms:.1f} "
            f"exact={'yes' if s.exact else 'no'} parts={s.parts}")


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--log", nargs="+", default=[], type=Path, help="launch 로그 파일")
    ap.add_argument("--bag", nargs="+", default=[], type=Path, help="rosbag2 폴더나 .mcap")
    ap.add_argument("--controller", help="이 이름만(로그의 이름, bag은 <이름>/compute_ms)")
    ap.add_argument("--topic", help="bag에서 읽을 토픽(기본: /compute_ms로 끝나는 모든 토픽)")
    ap.add_argument("--slow-ms", type=float, default=50.0,
                    help="bag에서 over_slow를 셀 문턱 ms(로그는 줄에 적힌 값, 기본 50)")
    ap.add_argument("--max-p50", type=float, help="기준: p50 ms 이하")
    ap.add_argument("--max-p95", type=float, help="기준: p95 ms 이하")
    ap.add_argument("--max-ms", type=float, help="기준: 최대 ms 이하")
    ap.add_argument("--max-over-slow", type=int, help="기준: slow_ms 초과 호출 수 이하")
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    if not args.log and not args.bag:
        build_parser().error("--log 또는 --bag이 필요하다")

    summaries = []
    if args.log:
        lines = []
        for path in args.log:
            lines.extend(path.read_text(encoding="utf-8", errors="replace").splitlines())
        summaries.extend(summarize_log(parse_log_lines(lines)))
    for bag in args.bag:
        for topic, values in read_bag_samples(bag, args.topic).items():
            s = summarize_samples(topic, values, args.slow_ms)
            if s:
                summaries.append(s)

    if args.controller:
        c = args.controller
        summaries = [s for s in summaries
                     if s.name == c or s.name.rstrip("/").endswith(f"/{c}/compute_ms")
                     or s.name == f"{c}/compute_ms"]
    if not summaries:
        print("no timing data")
        return 2

    any_check = False
    all_pass = True
    for s in summaries:
        print(format_summary(s))
        for label, value, limit, ok in check(s, args):
            any_check = True
            all_pass &= ok
            print(f"  check {label}<={limit:g}: {value:g} {'PASS' if ok else 'FAIL'}")
    if any_check:
        print(f"RESULT {'PASS' if all_pass else 'FAIL'}")
        return 0 if all_pass else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
