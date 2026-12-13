#!/usr/bin/env python3
"""보기 판 덮어쓰기 만들기(사용자 12-13 14:00 지시 2). 판정하는 판이 아니고 Gazebo로 보기만 한다.
  python3 make_watch_override.py --out <파일>      # 환경 값 TB_MIN_DEG · TB_MAX_DEG · TB_V_MAX · TB_V_MIN · TB_W · TB_CHECK_S · TB_SHAPE
- 어제 판 덮어쓰기 sim/fleet_gz_sim/nav_overrides/mppi_turnband.yaml의 사본에서 _tb 블록의 숫자 일곱만 바꾼다(turn_band_shape는 사본에 없어 더한다).
  TB_MAX_DEG는 바깥 RotationShim 문턱(angular_dist_threshold)도 같이 바꾼다(플러그인이 둘이 같기를 요구한다).
- 숫자는 실수로 쓴다(플러그인이 as_double로 읽어 정수면 죽는다). 범위는 플러그인 검사와 같다.
- 쓴 파일이 별칭 검사(tb_check.alias_errors)와 아래 검사를 통과해야 끝 코드 0이다. 아니면 1(띄우지 않는다).
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO / "results" / "2026-12-12" / "turn_band" / "scripts"))
import tb_check  # noqa: E402

BASE = tb_check.OVR / "mppi_turnband.yaml"
A3H = tb_check.OVR / "mppi_a3h.yaml"
A3G, TB = tb_check.A3G, tb_check.TB
# 환경 이름 → (플러그인 키 꼬리, 어제 값)
ENV = {"TB_MIN_DEG": ("min_deg", 29.0), "TB_MAX_DEG": ("max_deg", 75.0), "TB_V_MAX": ("v_max", 0.12),
       "TB_V_MIN": ("v_min", 0.03), "TB_W": ("w", 1.0), "TB_CHECK_S": ("check_s", 1.0),
       "TB_SHAPE": ("shape", 1.0)}  # 곡선 지수(사용자 12-13 14:45): 어제 판 플러그인에는 없어 1(직선)과 같다
OTHER_TB_ENV = {"TB_COMMIT", "TB_BUILD", "TB_ROOT", "TB_DOMAIN", "TB_SLOT", "TB_SCENE"}  # 숫자가 아닌 TB_ 이름


def numbers(env) -> dict[str, float]:
    """환경 값에서 숫자 일곱. 모르는 TB_ 이름, 숫자가 아닌 값, 플러그인 범위 밖이면 ValueError."""
    unknown = sorted(k for k in env if k.startswith("TB_") and k not in ENV and k not in OTHER_TB_ENV)
    if unknown:
        raise ValueError(f"unknown TB_ names {unknown}: use {sorted(ENV)}")
    n = {}
    for k, (key, default) in ENV.items():
        raw = env.get(k)
        try:
            n[key] = float(raw) if raw not in (None, "") else default
        except ValueError:
            raise ValueError(f"{k}={raw!r} is not a number") from None
        if not math.isfinite(n[key]):
            raise ValueError(f"{k}={raw!r} is not finite")
    if not (0.0 < n["min_deg"] < n["max_deg"] < 180.0):
        raise ValueError("need 0 < TB_MIN_DEG < TB_MAX_DEG < 180")
    if not (0.0 <= n["v_min"] <= n["v_max"] <= 1.0):
        raise ValueError("need 0 <= TB_V_MIN <= TB_V_MAX <= 1")
    if not (0.0 < n["w"] <= 5.0):
        raise ValueError("TB_W must be in (0, 5]")
    if not (0.0 < n["check_s"] <= 5.0):
        raise ValueError("TB_CHECK_S must be in (0, 5]")
    if not (1.0 <= n["shape"] <= 5.0):
        raise ValueError("TB_SHAPE must be in [1, 5]")
    return n


class _NoAlias(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def write(n: dict[str, float], out: Path) -> None:
    data = yaml.safe_load(BASE.read_text(encoding="utf-8"))
    tb = data["controller_server"]["ros__parameters"][TB]
    for key, v in n.items():
        tb["turn_band_" + key] = float(v)
    # 문턱은 max_deg가 어제 값(75)이면 원본 값(1.309)을 그대로 둔다. 다른 값이면 다시 셈
    if n["max_deg"] != ENV["TB_MAX_DEG"][1]:
        tb["angular_dist_threshold"] = round(math.radians(n["max_deg"]), 6)
    head = ("# 보기 판 덮어쓰기(results/2026-12-13/turn_band_watch/make_watch_override.py가 만듦, 판정용 아님).\n"
            f"# mppi_turnband.yaml 사본에서 {TB}의 숫자만 바꿈: "
            + ", ".join(f"{k} {v:g}" for k, v in n.items()) + "\n")
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(head + yaml.dump(data, Dumper=_NoAlias, sort_keys=False, allow_unicode=True), encoding="utf-8")


def errors(path: Path, n: dict[str, float]) -> list[str]:
    err = tb_check.alias_errors(path)
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    base = yaml.safe_load(BASE.read_text(encoding="utf-8"))
    p, ref = data["controller_server"]["ros__parameters"], tb_check.blocks(A3H)
    if p.get(A3G) != ref.get(A3G):
        err.append(f"{A3G} block differs from {A3H.name}")
    tb = p.get(TB)
    if tb is None:
        return err + [f"no {TB} block"]
    for k, v in tb_check.TB_KEYS.items():
        if k != "angular_dist_threshold" and tb.get(k) != v:
            err.append(f"{TB}.{k} = {tb.get(k)!r}, want {v!r}")
    for key, v in n.items():
        got = tb.get("turn_band_" + key)
        if not isinstance(got, float) or got != float(v):
            err.append(f"{TB}.turn_band_{key} = {got!r}, want {float(v)!r}")
    if abs(tb.get("angular_dist_threshold", 0.0) - math.radians(n["max_deg"])) > 1e-3:
        err.append("angular_dist_threshold does not match TB_MAX_DEG")
    allowed = set(tb_check.TB_KEYS) | {"turn_band_" + k for k in n}
    extra = sorted(k for k in set(tb) | set(ref[A3G]) if k not in allowed and tb.get(k) != ref[A3G].get(k))
    if extra:
        err.append(f"{TB} differs from A3g outside the turn band keys: {extra}")
    rest = {k: v for k, v in p.items() if k != TB}
    base_rest = {k: v for k, v in base["controller_server"]["ros__parameters"].items() if k != TB}
    if rest != base_rest or {k: v for k, v in data.items() if k != "controller_server"} != {
            k: v for k, v in base.items() if k != "controller_server"}:
        err.append(f"the file differs from {BASE.name} outside {TB}")
    for c in (A3G, TB, "FollowPathGoal"):
        if c not in p.get("controller_plugins", []):
            err.append(f"controller_plugins lacks {c}")
    return err


def shape_of(path: Path) -> float:
    """덮어쓰기 파일 _tb 블록의 turn_band_shape(반올림하지 않은 값). 키가 없으면 플러그인 기본값 1.0."""
    tb = yaml.safe_load(path.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"][TB]
    return float(tb.get("turn_band_shape", 1.0))


def main(argv=None) -> int:
    import os
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--out", type=Path)
    g.add_argument("--shape-of", type=Path, help="쓴 파일의 곡선 지수를 'repr %%.2f'로 찍는다(watch_tb.sh 확인용)")
    a = ap.parse_args(argv)
    if a.shape_of:
        p = shape_of(a.shape_of)
        print(repr(p), "%.2f" % p)  # %.2f는 플러그인 로그(C printf)와 같은 반올림
        return 0
    try:
        n = numbers(os.environ)
    except ValueError as e:
        print("watch override:", e)
        return 1
    write(n, a.out)
    err = errors(a.out, n)
    for e in err:
        print("watch override:", e)
    print("watch override:", "OK" if not err else "FAIL", a.out, " ".join(f"{k}={v:g}" for k, v in n.items()))
    return 1 if err else 0


if __name__ == "__main__":
    sys.exit(main())
