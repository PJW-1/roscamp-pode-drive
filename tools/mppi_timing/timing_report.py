#!/usr/bin/env python3
"""TimingShim 기록에서 controller 한 주기 계산 시간을 요약하고 기준과 견준다(읽기만).

입력은 둘 중 하나 이상:
  --log  launch 로그. TimingShim이 남긴 줄을 읽는다.
           "timing <이름>: n= p50= p95= max= over_slow= window_s= slow_ms= total_n="(창마다)
           "timing_total <이름>: n= p50= p95= max= over_slow= span_s= slow_ms="(deactivate 때 누적)
  --bag  rosbag2 폴더나 .mcap. "<이름>/compute_ms"(std_msgs/Float32) 토픽의 호출별 값을 읽는다.

로그는 파일마다, 그 안에서는 줄 순서대로 실행(configure 한 번)을 나눈다. total_n과 누적 줄의
n은 configure 이후 누적 호출 수다. 창 줄의 시작 호출 수(total_n - n)나 누적 줄의 n이 그
실행에서 앞서 본 누적 수보다 작으면 새 실행으로 친다. 실행마다 누적 줄이 있으면 마지막 누적
줄과 그 뒤의 창 줄(다시 activate한 뒤 누적 줄 없이 끊긴 몫)을 쓰고, 없으면 창 줄을 쓴다.
필수 키가 빠진 줄(잘린 줄, total_n이 없는 옛 창 줄)은 쓰지 않고 incomplete로 센다.

백분위는 nearest-rank(정렬해 ceil(p*n)번째)로 플러그인과 같다. bag의 호출별 값만 exact=yes다.
로그 값은 exact=no다: 누적 줄은 0.1 ms 칸의 위 끝값이고, 값은 찍힌 자릿수로 반올림돼 있으며,
부분(창, 실행)이 여럿이면 p50 · p95는 부분 값의 최대(전체 값의 위 끝)다. n과 over_slow는 합,
max는 최대다. 로그 값을 기준과 견줄 때는 반올림 반 단위(pad, 소수 둘째 자리면 0.005)를 더한
위쪽 값으로 판정한다.

visualize 진단 판은 판정에서 뺀다: start.sh의 MPPI_VISUALIZE=1이 launch 로그에 남기는 줄
"real_pode: mppi_visualize on"이 있는 로그, 또는 visualize가 켜져야 나오는 transformed_global_plan ·
optimal_trajectory 토픽에 메시지가 있는 bag은 visualize=yes로 따로 보고하고 기준에 견주지 않는다
(visualize가 계산 시간을 늘리므로 판정용 판과 섞지 않는다). 그 두 토픽을 담지 않은 진단 판 bag은
--viz-bag으로 준다(같이 따로 보고한다).

기준(--max-p50, --max-p95, --max-ms, --max-over-slow)은 사용자가 정해 준다. 끝 코드:
기준 미달이 하나라도 있으면 1, 아니고 자료가 없는 controller가 있으면 2, 그 밖에는 0.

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

# "timing FollowPathMPPI: n=200 p50=12.30 ..." (앞에 ROS 로그 머리가 붙어도 됨)
LINE_RE = re.compile(r"\b(timing|timing_total) (\S+):(.*)$")  # 콜론 바로 뒤에서 잘려도 잡는다
KV_RE = re.compile(r"(\w+)=([-+0-9.eE]+)")
COMMON_KEYS = ("n", "p50", "p95", "max", "over_slow", "slow_ms")
REQUIRED = {"timing": COMMON_KEYS + ("total_n",), "timing_total": COMMON_KEYS}
MS_KEYS = ("p50", "p95", "max")
VIZ_MARK = "mppi_visualize on"  # start.sh가 진단 판의 launch 로그에 남기는 표시
VIZ_TOPICS = ("transformed_global_plan", "optimal_trajectory")  # visualize 켠 판에서만 나온다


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
    pad: float = 0.0  # 반올림 반 단위: 기준 비교 때 ms 값에 더한다
    visualize: bool = False  # 진단 판(visualize 켬): 판정에서 뺀다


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


def half_unit(text):
    """찍힌 수의 반올림 반 단위: "12.30" → 0.005, "12" → 0.5."""
    decimals = len(text.split(".", 1)[1]) if "." in text else 0
    return 0.5 * 10.0 ** -decimals


def parse_line(line):
    """(tag, 이름, 기록) 또는 (tag, 이름, None: 필수 키 빠짐) 또는 None(TimingShim 줄 아님)."""
    m = LINE_RE.search(line)
    if not m:
        return None
    tag, name, body = m.groups()
    raw = dict(KV_RE.findall(body))
    if any(k not in raw for k in REQUIRED[tag]):
        return tag, name, None
    try:
        rec = {k: float(raw[k]) for k in REQUIRED[tag]}
    except ValueError:
        return tag, name, None
    for k in ("n", "over_slow", "total_n"):
        if k in rec:
            rec[k] = int(rec[k])
    rec["pad"] = max(half_unit(raw[k]) for k in MS_KEYS)
    return tag, name, rec


def split_runs(lines):
    """한 파일의 줄에서 {이름: [실행 부분 목록]}, {이름: 빠진 줄 수}, 본 이름 집합."""
    runs = {}   # 이름 → 끝난 실행들의 부분 목록
    cur = {}    # 이름 → {"total": rec|None, "after": [창], "windows": [창], "cum": int}
    incomplete = {}
    seen = set()

    def close(name):
        r = cur.pop(name, None)
        if r is None:
            return
        parts = ([r["total"]] + r["after"]) if r["total"] else r["windows"]
        parts = [p for p in parts if p["n"] > 0]  # 호출 없는 누적 줄은 자료가 아니다
        if parts:
            runs.setdefault(name, []).extend((("total" if r["total"] else "window"), p)
                                             for p in parts)

    for line in lines:
        parsed = parse_line(line)
        if parsed is None:
            continue
        tag, name, rec = parsed
        seen.add(name)
        if rec is None:
            incomplete[name] = incomplete.get(name, 0) + 1
            continue
        start = rec["total_n"] - rec["n"] if tag == "timing" else rec["n"]
        r = cur.get(name)
        if r is not None and start < r["cum"]:
            close(name)
            r = None
        if r is None:
            r = cur[name] = {"total": None, "after": [], "windows": [], "cum": 0}
        if tag == "timing":
            r["windows"].append(rec)
            if r["total"] is not None:
                r["after"].append(rec)
            r["cum"] = rec["total_n"]
        else:
            # 누적 줄은 그때까지의 창을 모두 덮는다
            r["total"] = rec
            r["after"] = []
            r["cum"] = rec["n"]
    for name in list(cur):
        close(name)
    return runs, incomplete, seen


def combine(name, parts):
    """(source, 부분) 목록을 합친다. 로그 값이라 exact=no."""
    recs = [p for _, p in parts]
    sources = {s for s, _ in parts}
    return Summary(name, sources.pop() if len(sources) == 1 else "mixed",
                   sum(p["n"] for p in recs),
                   max(p["p50"] for p in recs), max(p["p95"] for p in recs),
                   max(p["max"] for p in recs), sum(p["over_slow"] for p in recs),
                   recs[-1]["slow_ms"], exact=False, parts=len(recs),
                   pad=max(p["pad"] for p in recs))


def summarize_logs(files):
    """파일별 줄 목록에서 (요약 목록, {이름: 빠진 줄 수}, 자료 없는 이름 목록)."""
    parts = {}
    incomplete = {}
    seen = set()
    for lines in files:
        runs, inc, names = split_runs(lines)
        for name, p in runs.items():
            parts.setdefault(name, []).extend(p)
        for name, k in inc.items():
            incomplete[name] = incomplete.get(name, 0) + k
        seen |= names
    summaries = [combine(name, p) for name, p in parts.items()]
    no_data = sorted(seen - set(parts))
    return summaries, incomplete, no_data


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


def bag_visualize(bag):
    """bag에 visualize 때만 나오는 토픽의 메시지가 있으면 True."""
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    storage = "mcap" if str(bag).endswith(".mcap") else ""
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id=storage),
                rosbag2_py.ConverterOptions("", ""))
    return any(t.message_count > 0 and t.topic_metadata.name.endswith(VIZ_TOPICS)
               for t in reader.get_metadata().topics_with_message_count)


def check(summary, args):
    """기준마다 (이름, 견준 값, 기준, 통과). ms 값은 pad를 더한 위쪽 값으로 견준다."""
    rows = []
    for label, value, limit in (("p50", summary.p50 + summary.pad, args.max_p50),
                                ("p95", summary.p95 + summary.pad, args.max_p95),
                                ("max", summary.max + summary.pad, args.max_ms),
                                ("over_slow", summary.over_slow, args.max_over_slow)):
        if limit is not None:
            rows.append((label, value, limit, value <= limit))
    return rows


def format_summary(s):
    text = (f"{s.name} source={s.source} n={s.n} p50={s.p50:.2f} p95={s.p95:.2f} "
            f"max={s.max:.2f} over_slow={s.over_slow} slow_ms={s.slow_ms:.1f} "
            f"exact={'yes' if s.exact else 'no'} parts={s.parts}")
    return text + " visualize=yes" if s.visualize else text


def matches(name, controller):
    return (name == controller or name == f"{controller}/compute_ms"
            or name.endswith(f"/{controller}/compute_ms"))


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--log", nargs="+", default=[], type=Path, help="launch 로그 파일")
    ap.add_argument("--bag", nargs="+", default=[], type=Path, help="rosbag2 폴더나 .mcap")
    ap.add_argument("--viz-bag", nargs="+", default=[], type=Path,
                    help="visualize 진단 판 bag(시각화 토픽이 없어도 진단 판으로 따로 보고)")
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
    if not args.log and not args.bag and not args.viz_bag:
        build_parser().error("--log, --bag 또는 --viz-bag이 필요하다")

    summaries, incomplete, no_data = [], {}, []
    if args.log:
        files = [p.read_text(encoding="utf-8", errors="replace").splitlines() for p in args.log]
        # visualize 표시가 있는 로그는 따로 모아 판정용 로그와 섞지 않는다
        for viz in (False, True):
            group = [f for f in files if any(VIZ_MARK in line for line in f) == viz]
            if not group:
                continue
            part, inc, miss = summarize_logs(group)
            for s in part:
                s.visualize = viz
            summaries += part
            no_data += [(n, viz) for n in miss]
            for k, v in inc.items():
                incomplete[k] = incomplete.get(k, 0) + v
    for bag, declared in [(b, False) for b in args.bag] + [(b, True) for b in args.viz_bag]:
        viz = declared or bag_visualize(bag)
        for topic, values in read_bag_samples(bag, args.topic).items():
            s = summarize_samples(topic, values, args.slow_ms)
            if s:
                s.visualize = viz
                summaries.append(s)
            else:
                no_data.append((topic, viz))  # 토픽은 있는데 값이 없다
    # 같은 종류(판정용/진단) 다른 입력(같은 토픽의 다른 bag, 로그 이름과 bag 토픽이 서로 맞는 것)에
    # 자료가 있으면 자료 없음이 아니다. 진단 판 자료가 판정용 판의 자료 없음을 지우지 않는다
    missing = sorted({(n, viz) for n, viz in no_data
                      if not any((matches(s.name, n) or matches(n, s.name)) and s.visualize == viz
                                 for s in summaries)})

    if args.controller:
        c = args.controller
        summaries = [s for s in summaries if matches(s.name, c)]
        incomplete = {k: v for k, v in incomplete.items() if matches(k, c)}
        missing = [(k, viz) for k, viz in missing if matches(k, c)]
    for name, k in sorted(incomplete.items()):
        print(f"warning: {name}: {k} incomplete line(s) skipped")
    for name, viz in missing:
        print(f"{name}: no timing data{' (diagnostic run)' if viz else ''}")
    # 진단 판의 자료 없음은 알리기만 하고 판정에 넣지 않는다
    no_data = [n for n, viz in missing if not viz]
    if not summaries:
        print("no timing data")
        return 2

    wanted = any(v is not None for v in (args.max_p50, args.max_p95, args.max_ms,
                                          args.max_over_slow))
    any_check = False
    all_pass = True
    for s in summaries:
        print(format_summary(s))
        if s.visualize:
            print("  diagnostic run (visualize on): not checked")
            continue
        for label, value, limit, ok in check(s, args):
            any_check = True
            all_pass &= ok
            print(f"  check {label}<={limit:g}: {value:g} {'PASS' if ok else 'FAIL'}")
    if any_check and not all_pass:
        print("RESULT FAIL")
        return 1
    if no_data or (wanted and not any_check):
        print("RESULT NO_DATA")
        return 2
    if any_check:
        print("RESULT PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
