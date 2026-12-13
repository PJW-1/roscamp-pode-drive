#!/usr/bin/env python3
"""보기 판 칸이 끝난 뒤, 구간마다 짧은 기록(bag)까지 써서 한 줄을 더 찍는다(사용자 12-13 14:2x 지시 3). 판정하지 않는다.
  python3 watch_detail.py --legs <칸>/legs --bag <칸>/<장면>/bag --scene <장면 yaml> [--out lines.txt]
한 줄에 더하는 것:
- 0.5 s 넘는 멈춤마다 시각(구간 시작부터 s) · 각(그때 받아 둔 plan_kept로 잰 shim 각, 로봇이 믿던 자세 · 참 자세 °) · 낸 쪽.
  멈춤 찾기 · 각 · 출처는 stop_cause.stop_rows 그대로다(수는 tb_judge.long_stops와 같아야 함). 낸 쪽 이름:
  MPPI(멈춤 안 명령이 모두 compute_ms와 맞음), RotationShim 방향 뒤집기(대부분 v=0 · compute 없음이고 멈춤 안 w 부호가
  처음과 끝에서 다름), RotationShim(같은 조건, 부호 같음), TB(멈춤 안 TB 구간 명령이 반을 넘음), 그 밖은 stop_rows 이름.
  v=0 · compute 없음 명령은 TB 제자리 회전에서도 나오므로 "RotationShim"은 "대부분"이다(stop_cause/README.md).
- 길 뒤집힘 수: 구간 안에서 새 plan_kept를 받은 순간, 새 길과 바로 앞 길 각각에서 몸에 가장 가까운 점으로부터 길을 따라
  0.15 m(RotationShim forward_sampling_distance) 간 점의 방향 차이가 60° 넘는 일. 앞 길의 처음부터 재면 이미 지나간 점을
  뒤로 보게 되므로 가까운 점부터 잰다. 자세는 로봇이 믿던 자세(bag /pode1/tf map→odom ∘ odom→base_footprint)이고 괄호는
  참 자세로 센 수다. 구간 안에 추정 자세가 없으면 "?"로 적는다(0과 구분).
- AMCL 방향 오차 최대: bag /pode1/amcl_pose의 방향과 그 header 시각(scan 시각)에 가장 가까운 참 자세(sim/truth) 방향의
  차이(°) 가운데 절댓값 최대.
- 출처 분류의 문턱은 controller마다 덮어쓰기 파일에서 읽는다(--override): 바깥 RotationShim 문턱(angular_dist_threshold,
  TB 75° · A3g 0.5 rad = 28.65°)과 TB 구간 아래 끝(turn_band_min_deg, A3g는 0).
"""
from __future__ import annotations

import argparse
import bisect
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "stop_cause"))
sys.path.insert(0, str(HERE))
import est_pose as ep  # noqa: E402
import stop_cause as sc  # noqa: E402
import watch_line as wl  # noqa: E402

tj, sm, mt, mv = sc.tj, wl.sm, wl.mt, wl.mv
FLIP_DEG = 60.0
SAMPLE_M = 0.15  # RotationShim forward_sampling_distance(두 블록 모두 0.15)
NS = "/pode1"


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def read_bag(bag):
    """bag에서 (로봇이 믿던 자세 [t, x, y, yaw] 목록, amcl_pose [t, yaw] 목록). 시각은 bag 받은 시각(sim)."""
    import rosbag2_py
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    rd.set_filter(rosbag2_py.StorageFilter(topics=[f"{NS}/tf", f"{NS}/amcl_pose"]))
    map_odom, est, amcl = None, [], []
    while rd.has_next():
        topic, data, t_ns = rd.read_next()
        t = t_ns * 1e-9
        if topic == f"{NS}/amcl_pose":
            m = deserialize_message(data, PoseWithCovarianceStamped)
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9  # scan 시각(sim)
            amcl.append([stamp, ep.yaw_of(m.pose.pose.orientation)])
            continue
        for tr in deserialize_message(data, TFMessage).transforms:
            p = tr.transform.translation
            xf = (p.x, p.y, ep.yaw_of(tr.transform.rotation))
            if (tr.header.frame_id, tr.child_frame_id) == ("map", "odom"):
                map_odom = xf
            elif (tr.header.frame_id, tr.child_frame_id) == ("odom", "base_footprint") and map_odom is not None:
                est.append([t, *ep.compose(map_odom, xf)])
    return est, amcl


def along_angle(path, pose, d=SAMPLE_M):
    """path에서 pose에 가장 가까운 점부터 길을 따라 d 간 점의 방향과 몸 방향의 차이(°, 왼쪽 +). 점이 하나뿐이면 None."""
    if len(path) < 2:
        return None
    cum = [0.0]
    for a, b in zip(path, path[1:]):
        cum.append(cum[-1] + math.dist(a, b))
    best = (math.inf, 0.0)
    for k, (a, b) in enumerate(zip(path, path[1:])):
        ax, ay = b[0] - a[0], b[1] - a[1]
        n = ax * ax + ay * ay
        u = 0.0 if n == 0 else max(0.0, min(1.0, ((pose[0] - a[0]) * ax + (pose[1] - a[1]) * ay) / n))
        dist = math.dist(pose[:2], (a[0] + u * ax, a[1] + u * ay))
        if dist < best[0]:
            best = (dist, cum[k] + u * math.sqrt(n))
    q = min(best[1] + d, cum[-1])
    k = max(0, min(len(path) - 2, next((i for i in range(len(cum) - 1) if cum[i + 1] >= q), len(path) - 2)))
    seg = cum[k + 1] - cum[k]
    u = 0.0 if seg == 0 else (q - cum[k]) / seg
    px, py = path[k][0] + u * (path[k + 1][0] - path[k][0]), path[k][1] + u * (path[k + 1][1] - path[k][1])
    if math.hypot(px - pose[0], py - pose[1]) < 1e-6:
        return None
    return wrap_deg(math.degrees(math.atan2(py - pose[1], px - pose[0]) - pose[2]))


def nearest(samples, t):
    """[t, ...] 목록에서 시각이 t에 가장 가까운 것."""
    ts = [p[0] for p in samples]
    i = bisect.bisect_left(ts, t)
    cand = [k for k in (i - 1, i) if 0 <= k < len(samples)]
    return samples[min(cand, key=lambda k: abs(ts[k] - t))]


def flips(rec, poses):
    """구간 안 새 plan_kept마다 (받은 시각 - 구간 시작 s, 앞 길 각 °, 새 길 각 °) 가운데 60° 넘게 튄 것.
    구간 안에 자세가 하나도 없으면 None(셀 수 없음)."""
    t0, t1 = rec["t_start"], rec["t_end"]
    poses = [p for p in poses if t0 - 1.0 <= p[0] <= t1]
    if not poses:
        return None
    kept = [k for k in rec.get("kept", []) if k[1]]
    out = []
    for prev, new in zip(kept, kept[1:]):
        if not (t0 <= new[0] <= t1):
            continue
        pose = nearest(poses, new[0])[1:4]
        a0, a1 = along_angle(prev[1], pose), along_angle(new[1], pose)
        if a0 is not None and a1 is not None and abs(wrap_deg(a1 - a0)) > FLIP_DEG:
            out.append((new[0] - t0, a0, a1))
    return out


def fmt_err(err):
    """AMCL 방향 오차를 소수 한 자리로(판 전 기준 5° · 20° 경계를 정수 반올림으로 흐리지 않게, Codex 12-13 15:0x)."""
    return "?" if err is None else f"{err:+.1f}"


def amcl_err_max(rec, amcl):
    t0, t1 = rec["t_start"], rec["t_end"]
    truth = tj.within(rec["truth"], t0, t1)
    errs = [wrap_deg(math.degrees(y - nearest(truth, t)[3])) for t, y in amcl if t0 <= t <= t1] if truth else []
    return (max(errs, key=abs), len(errs)) if errs else (None, 0)


def who_stopped(row, tb=True):
    """tb=False(A3g)면 TB가 없으므로 v=0 · compute 없음은 RotationShim뿐이다."""
    src, labels = row["source"], row["stop_labels"]
    n = sum(labels.values())
    if tb and labels.get("other", 0) * 2 > n:
        return "TB"
    if not tb and src.startswith("RotationShim 또는"):
        src = "대부분 RotationShim"
    if src.startswith("대부분 RotationShim"):
        w0, w1 = row["stop_w_first_last"]
        name = "RotationShim 방향 뒤집기" if w0 * w1 < 0 else "RotationShim"
        return name + ("(경계)" if src.endswith("(경계)") else "")
    return src


def band_for(rec, override):
    """(구간 아래 끝 °, 바깥 RotationShim 문턱 °): 덮어쓰기 파일의 그 controller 블록에서."""
    import yaml
    p = yaml.safe_load(Path(override).read_text(encoding="utf-8"))["controller_server"]["ros__parameters"][rec["controller"]]
    return float(p.get("turn_band_min_deg", 0.0)), math.degrees(float(p["angular_dist_threshold"]))


def detail_line(rec, scene, est, amcl, override):
    cfg = {**mv.load(scene), "cmd_period_s": 0.05}
    sc.BAND_DEG = band_for(rec, override)
    rows = sc.stop_rows(rec, cfg, mt.footprint(), mt.arena_rects(), est)
    n = tj.long_stops(rec, cfg["turn_wz"], cfg["arrive_m"])
    if len(rows) != n:
        raise RuntimeError(f"stop count {len(rows)} differs from tb_judge.long_stops {n}")
    t0 = rec["t_start"]
    f = (lambda x: "?" if x is None else f"{x:.0f}")
    stops = "; ".join(f"{r['t_start'] - t0:.1f} s · {f(r['shim_est_deg'])}°(참 {f(r['shim_deg'])}°) · {who_stopped(r, rec['controller'].endswith('_tb'))}"
                      for r in rows)
    fe, ft = flips(rec, est), flips(rec, rec["truth"])
    cnt = (lambda x: "?" if x is None else str(len(x)))
    err, n_amcl = amcl_err_max(rec, amcl)
    who = "TB" if rec["controller"].endswith("_tb") else "A3g"
    return (f"{who} 판 {rec.get('repeat')} 더: 멈춤 {len(rows)}" + (f" [{stops}]" if rows else "")
            + f" · 길 뒤집힘 {cnt(fe)}(참 자세로 {cnt(ft)})"
            + (" [" + "; ".join(f"{s:.1f} s {a0:.0f}°→{a1:.0f}°" for s, a0, a1 in fe) + "]" if fe else "")
            + f" · AMCL 방향 오차 최대 {fmt_err(err)}°(amcl_pose {n_amcl}개)")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--legs", type=Path, required=True)
    ap.add_argument("--bag", type=Path, required=True)
    ap.add_argument("--scene", type=Path, required=True)
    ap.add_argument("--override", type=Path, required=True, help="그 칸의 덮어쓰기 파일(문턱을 읽음)")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    est, amcl = read_bag(a.bag)
    failed = 0
    for f in sorted(a.legs.glob("*.json"), key=lambda x: x.stat().st_mtime):
        try:
            line = detail_line(json.loads(f.read_text(encoding="utf-8")), a.scene, est, amcl, a.override)
        except Exception as e:  # 보기용: 한 구간이 틀려도 다음 줄은 찍는다
            failed += 1
            line = f"{f.name}: 더한 줄 계산 실패 {type(e).__name__}: {e}"
        print(line, flush=True)
        if a.out:
            with a.out.open("a", encoding="utf-8") as o:
                o.write(line + "\n")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
