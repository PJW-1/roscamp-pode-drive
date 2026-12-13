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
import ast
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
OTHER_TB_ENV = {"TB_COMMIT", "TB_BUILD", "TB_ROOT", "TB_DOMAIN", "TB_SLOT", "TB_SCENE", "TB_AMCL"}  # 숫자가 아닌 TB_ 이름
# AMCL(사용자 12-13 15:00): sim(기본)은 launch_parts.SIM_AMCL이 실물 값을 덮은 그대로, real은 그 키들을 실물 값으로 다시 덮는다
AMCL_MODES = ("sim", "real")
NAV2 = REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
LAUNCH_PARTS = REPO / "sim" / "fleet_gz_sim" / "fleet_gz_sim" / "launch_parts.py"


def amcl_mode(env) -> str:
    mode = env.get("TB_AMCL") or "sim"
    if mode not in AMCL_MODES:
        raise ValueError(f"TB_AMCL={mode!r}: use sim or real")
    return mode


def sim_amcl() -> dict:
    """launch_parts.SIM_AMCL(시뮬이 실물 AMCL에 덮는 값). launch 모듈 없이 읽으려고 소스에서 값만 꺼낸다."""
    for node in ast.parse(LAUNCH_PARTS.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "SIM_AMCL" for t in node.targets):
            return ast.literal_eval(node.value)
    raise ValueError(f"no SIM_AMCL in {LAUNCH_PARTS}")


def real_amcl() -> dict:
    """SIM_AMCL이 덮는 키들의 실물 값(nav2_params.yaml amcl 블록, 타입 그대로: max_beams는 정수)."""
    real = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["amcl"]["ros__parameters"]
    return {k: real[k] for k in sim_amcl()}


def expected_amcl(mode: str) -> dict:
    return real_amcl() if mode == "real" else sim_amcl()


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


def write(n: dict[str, float], out: Path, amcl: str = "sim") -> None:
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
    if amcl == "real":  # nav_overrides는 SIM_AMCL 뒤에 합쳐지므로(launch_parts.sim_nav_params) 실물 값이 이긴다
        data["amcl"] = {"ros__parameters": real_amcl()}
        head += "# TB_AMCL=real: amcl은 SIM_AMCL 대신 실물 nav2_params.yaml 값\n"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(head + yaml.dump(data, Dumper=_NoAlias, sort_keys=False, allow_unicode=True), encoding="utf-8")


def errors(path: Path, n: dict[str, float], amcl: str = "sim") -> list[str]:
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
    want_amcl = {"ros__parameters": real_amcl()} if amcl == "real" else None
    if data.get("amcl") != want_amcl:
        err.append(f"amcl block is {data.get('amcl')!r}, want {want_amcl!r} (TB_AMCL={amcl})")
    rest = {k: v for k, v in p.items() if k != TB}
    base_rest = {k: v for k, v in base["controller_server"]["ros__parameters"].items() if k != TB}
    if rest != base_rest or {k: v for k, v in data.items() if k not in ("controller_server", "amcl")} != {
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


def amcl_check(path: Path, mode: str) -> tuple[bool, str]:
    """판이 도는 중 'ros2 param get /pode1/amcl <키>'로 남긴 줄('<키> Double value is: 0.5')을 기대 값과 맞춘다."""
    got = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        key, _, rest = line.partition(" ")
        if " value is: " in rest:
            try:
                got[key] = float(rest.rsplit(" value is: ", 1)[1])
            except ValueError:
                pass
    want = expected_amcl(mode)
    bad = [k for k, v in want.items() if k not in got or abs(got[k] - float(v)) > 1e-9]
    text = " ".join(f"{k}={got.get(k, 'none')}" for k in want)
    return (not bad), ("OK " if not bad else f"FAIL (want {mode} {want}) ") + text


def main(argv=None) -> int:
    import os
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--out", type=Path)
    g.add_argument("--shape-of", type=Path, help="쓴 파일의 곡선 지수를 'repr %%.2f'로 찍는다(watch_tb.sh 확인용)")
    g.add_argument("--amcl-check", nargs=2, metavar=("PARAMS_TXT", "MODE"),
                   help="판 중에 읽은 /pode1/amcl 값이 MODE(sim | real) 값과 같은지")
    a = ap.parse_args(argv)
    if a.amcl_check:
        ok, text = amcl_check(Path(a.amcl_check[0]), a.amcl_check[1])
        print("amcl params:", text)
        return 0 if ok else 1
    if a.shape_of:
        p = shape_of(a.shape_of)
        print(repr(p), "%.2f" % p)  # %.2f는 플러그인 로그(C printf)와 같은 반올림
        return 0
    try:
        n = numbers(os.environ)
        mode = amcl_mode(os.environ)
    except ValueError as e:
        print("watch override:", e)
        return 1
    write(n, a.out, amcl=mode)
    err = errors(a.out, n, amcl=mode)
    for e in err:
        print("watch override:", e)
    print("watch override:", "OK" if not err else "FAIL", a.out, " ".join(f"{k}={v:g}" for k, v in n.items()), f"amcl={mode}")
    return 1 if err else 0


if __name__ == "__main__":
    sys.exit(main())
