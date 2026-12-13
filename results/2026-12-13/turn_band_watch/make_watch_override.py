#!/usr/bin/env python3
"""보기 판 덮어쓰기 만들기(사용자 12-13 14:00 지시 2). 판정하는 판이 아니고 Gazebo로 보기만 한다.
  python3 make_watch_override.py --out <파일>      # 환경 값 TB_MIN_DEG · TB_MAX_DEG · TB_V_MAX · TB_V_MIN · TB_W · TB_CHECK_S · TB_SHAPE
                                                 #       · TB_KNEE_DEG · TB_KNEE_V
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
       "TB_SHAPE": ("shape", 1.0),  # 곡선 지수(사용자 12-13 14:45): 어제 판 플러그인에는 없어 1(직선)과 같다
       # 꺾인 직선(사용자 12-13 15:20): knee_deg 0이면 끔. 켜면 min → knee에서 v_max → knee_v, knee → max에서 knee_v → v_min
       "TB_KNEE_DEG": ("knee_deg", 0.0), "TB_KNEE_V": ("knee_v", 0.0)}
OTHER_TB_ENV = {"TB_COMMIT", "TB_BUILD", "TB_ROOT", "TB_DOMAIN", "TB_SLOT", "TB_SCENE", "TB_AMCL"}  # 숫자가 아닌 TB_ 이름
# AMCL(사용자 12-13 15:00 · 15:20): real(기본)은 SIM_AMCL이 덮는 키들을 실물 값으로 다시 덮고, sim은 SIM_AMCL 그대로다
AMCL_MODES = ("sim", "real")
NAV2 = REPO / "pode" / "pode_nav_config" / "params" / "nav2_params.yaml"
LAUNCH_PARTS = REPO / "sim" / "fleet_gz_sim" / "fleet_gz_sim" / "launch_parts.py"


def amcl_mode(env) -> str:
    mode = env.get("TB_AMCL") or "real"  # 사용자 12-13 15:20: 지도 밖 물체가 있는 보기 판은 real이 기본
    if mode not in AMCL_MODES:
        raise ValueError(f"TB_AMCL={mode!r}: use sim or real")
    return mode


# B2 몸 여유(사용자 12-13 15:55): local costmap footprint_padding. 비면 덮지 않는다(nav2_params.yaml 0.0 그대로)
PAD_ENV = "WATCH_LOCAL_PAD"
PAD_MAX = 0.02
LOCAL = ("local_costmap", "local_costmap", "ros__parameters")


def local_pad(env) -> float | None:
    """WATCH_LOCAL_PAD(m). 비면 None, 숫자가 아니거나 [0, 0.02] 밖이면 ValueError."""
    raw = env.get(PAD_ENV, "")
    if raw in (None, ""):
        return None
    try:
        v = float(raw)
    except ValueError:
        raise ValueError(f"{PAD_ENV}={raw!r} is not a number") from None
    if not (math.isfinite(v) and 0.0 <= v <= PAD_MAX):
        raise ValueError(f"{PAD_ENV}={raw!r} must be in [0, {PAD_MAX}]")
    return v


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
    if n["knee_deg"] != 0.0:  # 플러그인 configure와 같은 조건
        if env.get("TB_KNEE_V") in (None, ""):  # 플러그인처럼 꼭 준다(v_min 0이면 기본 0이 범위를 통과하므로, Codex 12-13 15:2x)
            raise ValueError("TB_KNEE_V must be given when TB_KNEE_DEG is on")
        if not (n["min_deg"] < n["knee_deg"] < n["max_deg"]):
            raise ValueError("TB_KNEE_DEG must be 0 (off) or between TB_MIN_DEG and TB_MAX_DEG")
        if not (n["v_min"] <= n["knee_v"] <= n["v_max"]):
            raise ValueError("TB_KNEE_V must be in [TB_V_MIN, TB_V_MAX] when TB_KNEE_DEG is on")
        if n["shape"] != 1.0:
            raise ValueError("TB_SHAPE must be 1 when TB_KNEE_DEG is on")
    return n


class _NoAlias(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def write(n: dict[str, float], out: Path, amcl: str = "real", pad: float | None = None) -> None:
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
    if pad is not None:  # nav_overrides는 깊게 합쳐지므로 이 키 하나만 바뀐다(launch_parts.merge)
        data[LOCAL[0]] = {LOCAL[1]: {LOCAL[2]: {"footprint_padding": float(pad)}}}
        head += f"# {PAD_ENV}: local costmap footprint_padding {float(pad):g} m(B2 몸 여유 보기 판)\n"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(head + yaml.dump(data, Dumper=_NoAlias, sort_keys=False, allow_unicode=True), encoding="utf-8")


def errors(path: Path, n: dict[str, float], amcl: str = "real", pad: float | None = None) -> list[str]:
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
    want_local = None if pad is None else {LOCAL[1]: {LOCAL[2]: {"footprint_padding": float(pad)}}}
    got_local = data.get(LOCAL[0])
    if got_local != want_local or (pad is not None and type(
            got_local[LOCAL[1]][LOCAL[2]]["footprint_padding"]) is not float):
        err.append(f"local_costmap block is {got_local!r}, want {want_local!r} ({PAD_ENV}={pad})")
    rest = {k: v for k, v in p.items() if k != TB}
    base_rest = {k: v for k, v in base["controller_server"]["ros__parameters"].items() if k != TB}
    if rest != base_rest or {k: v for k, v in data.items() if k not in ("controller_server", "amcl", LOCAL[0])} != {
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


def knee_of(path: Path) -> tuple[float, float]:
    """덮어쓰기 파일 _tb 블록의 (turn_band_knee_deg, turn_band_knee_v). 키가 없으면 (0, 0) = 끔."""
    tb = yaml.safe_load(path.read_text(encoding="utf-8"))["controller_server"]["ros__parameters"][TB]
    return float(tb.get("turn_band_knee_deg", 0.0)), float(tb.get("turn_band_knee_v", 0.0))


def knee_log_errors(cfg: str, path: Path) -> list[str]:
    """플러그인 configure 줄(cfg)에 덮어쓰기 파일의 knee가 찍혔는지. 끔(0)이면 확인하지 않는다(어제 플러그인도 같은 출력).
    플러그인은 각을 라디안으로 바꿔 쥐고 로그에 다시 도로 바꿔 찍으므로, 같은 순서로 계산해 같은 printf 꼴로 맞춘다."""
    k, kv = knee_of(path)
    if k == 0.0:
        return []
    want = "knee %.3f deg v %.4f," % ((k * math.pi / 180.0) * 180.0 / math.pi, kv)
    return [] if want in cfg else [f"want '{want[:-1]}' in the configure line"]


def amcl_check(path: Path, mode: str, after: str | None = None) -> tuple[bool, str]:
    """판 중 읽기 파일(watch_tb.sh amcl_read)을 기대 값과 맞춘다. 여섯 키를 다 읽은 묶음마다 'set <시각> 키=값 ...' 한 줄이다.
    다 읽은 묶음이 하나 이상이고, 모든 묶음이 기대 값과 같아야 통과(launch를 다시 띄운 새 노드도 맞아야 함). 값은 유한해야 한다.
    after('HH:MM:SS', 같은 날): launch를 다시 띄웠을 때 앞 launch 로그가 끝난 시각. 그 뒤에 읽은 묶음이 하나 이상 있어야 한다."""
    want = expected_amcl(mode)
    sets = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line.startswith("set "):
            continue
        got = {"_t": line.split()[1] if len(line.split()) > 1 else ""}
        for tok in line.split()[2:]:
            k, _, v = tok.partition("=")
            try:
                got[k] = float(v)
            except ValueError:
                got[k] = None
        sets.append(got)
    bad = []
    for i, got in enumerate(sets):
        for k, v in want.items():
            g = got.get(k)
            if g is None or not math.isfinite(g) or abs(g - float(v)) > 1e-9:
                bad.append(f"set {i + 1} {k}={g}")
    if after is not None and not any(g["_t"] >= after for g in sets):
        bad.append(f"no complete set after {after} (the relaunch)")
    ok = bool(sets) and not bad
    last = " ".join(f"{k}={sets[-1].get(k)}" for k in want) if sets else "no complete set"
    head = "OK" if ok else f"FAIL (want {mode} {want}; {', '.join(bad) or 'no complete set'})"
    return ok, f"{head} {len(sets)} sets, last: {last}"


def pad_check(path: Path, pad: float) -> tuple[bool, str]:
    """판 중 읽기 파일(watch_tb.sh pad_read: 'set <시각> footprint_padding=<값>')이 모두 pad와 같은지. 하나 이상 있어야 한다."""
    vals = []
    for line in path.read_text(encoding="utf-8").splitlines():
        if line.startswith("set ") and "footprint_padding=" in line:
            try:
                vals.append(float(line.split("footprint_padding=")[1].split()[0]))
            except ValueError:
                vals.append(float("nan"))
    bad = [v for v in vals if not (math.isfinite(v) and abs(v - pad) <= 1e-9)]
    ok = bool(vals) and not bad
    head = "OK" if ok else f"FAIL (want {pad:g}; got {bad or 'no read'})"
    return ok, f"{head} {len(vals)} reads, last {vals[-1] if vals else None}"


def amcl_base_errors(installed: Path) -> list[str]:
    """설치본 nav2_params.yaml의 amcl 블록이 저장소 실물 블록과 같은지(launch는 설치본을 바탕으로 쓴다). 다른 키 목록."""
    a = yaml.safe_load(installed.read_text(encoding="utf-8"))["amcl"]["ros__parameters"]
    b = yaml.safe_load(NAV2.read_text(encoding="utf-8"))["amcl"]["ros__parameters"]
    # 키가 있는지 · 자료형 · 값을 모두 본다(False == 0, 없는 키와 null을 같게 보지 않게, Codex 2회차 지적 3)
    miss = object()
    return [f"{k}: installed {a.get(k, '(none)')!r}, repo {b.get(k, '(none)')!r}" for k in sorted(set(a) | set(b))
            if type(a.get(k, miss)) is not type(b.get(k, miss)) or a.get(k, miss) != b.get(k, miss)]


def main(argv=None) -> int:
    import os
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--out", type=Path)
    g.add_argument("--shape-of", type=Path, help="쓴 파일의 곡선 지수를 'repr %%.2f'로 찍는다(watch_tb.sh 확인용)")
    g.add_argument("--knee-of", type=Path, help="쓴 파일의 turn_band_knee_deg를 repr로 찍는다(watch_tb.sh 확인용, 0.0 = 끔)")
    g.add_argument("--knee-log-check", nargs=2, metavar=("OVERRIDE", "CONFIGURE_LINE"),
                   help="플러그인 configure 줄에 덮어쓰기 파일의 knee가 찍혔는지(끔이면 통과)")
    g.add_argument("--amcl-check", nargs=2, metavar=("PARAMS_TXT", "MODE"),
                   help="판 중에 읽은 /pode1/amcl 값이 MODE(sim | real) 값과 같은지")
    g.add_argument("--amcl-base-errors", type=Path, metavar="INSTALLED_NAV2_PARAMS",
                   help="설치본 nav2_params.yaml의 amcl 블록이 저장소 실물 블록과 같은지")
    g.add_argument("--pad-check", nargs=2, metavar=("PAD_TXT", "PAD"),
                   help="판 중에 읽은 local footprint_padding이 모두 PAD와 같은지")
    ap.add_argument("--after", metavar="HH:MM:SS", help="--amcl-check: 이 시각 뒤에 읽은 묶음이 있어야 함(launch 다시 띄움)")
    a = ap.parse_args(argv)
    if a.amcl_base_errors:
        err = amcl_base_errors(a.amcl_base_errors)
        print("amcl base:", "OK" if not err else "FAIL " + "; ".join(err), a.amcl_base_errors)
        return 1 if err else 0
    if a.amcl_check:
        ok, text = amcl_check(Path(a.amcl_check[0]), a.amcl_check[1], after=a.after)
        print("amcl params:", text)
        return 0 if ok else 1
    if a.pad_check:
        ok, text = pad_check(Path(a.pad_check[0]), float(a.pad_check[1]))
        print("local pad:", text)
        return 0 if ok else 1
    if a.knee_of:
        print(repr(knee_of(a.knee_of)[0]))
        return 0
    if a.knee_log_check:
        err = knee_log_errors(a.knee_log_check[1], Path(a.knee_log_check[0]))
        print("plugin knee:", "OK" if not err else "FAIL " + "; ".join(err))
        return 1 if err else 0
    if a.shape_of:
        p = shape_of(a.shape_of)
        print(repr(p), "%.2f" % p)  # %.2f는 플러그인 로그(C printf)와 같은 반올림
        return 0
    try:
        n = numbers(os.environ)
        mode = amcl_mode(os.environ)
        pad = local_pad(os.environ)
    except ValueError as e:
        print("watch override:", e)
        return 1
    write(n, a.out, amcl=mode, pad=pad)
    err = errors(a.out, n, amcl=mode, pad=pad)
    for e in err:
        print("watch override:", e)
    print("watch override:", "OK" if not err else "FAIL", a.out, " ".join(f"{k}={v:g}" for k, v in n.items()), f"amcl={mode}" + ("" if pad is None else f" local_pad={pad:g}"))
    return 1 if err else 0


if __name__ == "__main__":
    sys.exit(main())
