#!/usr/bin/env python3
"""MPPI(A3g) ETA 프로필 세 값을 12-14 실물 관제 기록 재생으로 잰다. 규칙 · 상수는 12-11 eta_rpp.py 그대로다.

    python3 eta_mppi.py --run s3=<기록.jsonl 또는 .jsonl.gz>@<관제 코드 뿌리> ... --robot-code <로봇 코드 뿌리> \
        [--ref s5_rpp2=<기록>@<코드>] [--json out.json] [--scan] [--label "..."] > table.md

기준은 같은 폴더의 criteria.md다. eta_rpp.py와 다른 점
- 판마다 그 판을 돌린 관제 코드로 재생한다. 한 프로세스에 두 코드가 섞이지 않게 판마다 --worker 프로세스를 띄운다.
- nav_goal_tolerance_m은 로봇 코드의 general_goal_checker 값, 회전 출발점은 A3g 블록의 RotationShim 값이다.
- 깨끗한 조각이 30개 아래면 판정은 "재지 못함"(UNMEASURED)이다. 늘리기 판은 없다.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "2026-12-11" / "eta_rpp"))
import eta_rpp as E  # noqa: E402

A3G_BLOCK = "FollowPathMPPI_G_settle_A3_e_f_g"
MIN_CLEAN_LEGS = 30


# ---- 판마다 따로 도는 재생 프로세스 ----
def worker(a) -> int:
    replay = E.load_replay(a.code)
    profiles = json.loads(Path(a.profiles).read_text(encoding="utf-8"))
    same, smp, ends, poses, _, why = E.replay_run(replay, Path(a.record), a.name, profiles)
    out = {"same": same, "why": why, "samples": smp,
           "ends": [[k[0], k[1], t] for k, t in ends.items()],
           "poses": {r: p.p for r, p in poses.items()}}
    Path(a.out).write_text(json.dumps(out), encoding="utf-8")
    return 0


def run_worker(name, record, code, profiles, tmp):
    """(same, 표본, 조각 끝 {(주문, seq): t}, 자세 {로봇: Poses}, 까닭)."""
    pf, of = tmp / f"{name}_profiles.json", tmp / f"{name}_out.json"
    pf.write_text(json.dumps(profiles), encoding="utf-8")
    subprocess.run([sys.executable, str(Path(__file__).resolve()), "--worker", "--name", name,
                    "--record", str(record), "--code", str(code), "--profiles", str(pf), "--out", str(of)],
                   check=True)
    d = json.loads(of.read_text(encoding="utf-8"))
    ends = {(o, s): t for o, s, t in d["ends"]}
    poses = {r: E.Poses([tuple(x) for x in v]) for r, v in d["poses"].items()}
    return d["same"], d["samples"], ends, poses, d["why"]


def read_robot_values(root):
    """(general_goal_checker xy_goal_tolerance, A3g RotationShim rotate_to_heading_angular_vel)."""
    import yaml
    cfg = Path(root) / "pode/pode_nav_config/params"
    nav = yaml.safe_load((cfg / "nav2_params.yaml").read_text("utf-8"))
    tol = nav["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
    blk = yaml.safe_load((cfg / "nav_ctl_blocks.yaml").read_text("utf-8"))
    rps = blk["controller_server"]["ros__parameters"][A3G_BLOCK]["rotate_to_heading_angular_vel"]
    return tol, rps


def verdict_line(base: str, n_runs: int, n_clean: int, n_turn: int) -> str:
    """criteria.md 3절: 판 수 → 깨끗한 조각 수 → eta_rpp.decide 순서. 회전 조각이 모자라면 어느 판정에도 덧붙인다."""
    if n_runs < 3:
        line = base
    elif n_clean < MIN_CLEAN_LEGS:
        line = f"UNMEASURED: clean nav_goal legs {n_clean} < {MIN_CLEAN_LEGS}"
    else:
        line = base
    if n_turn < E.TURN_MIN_LEGS:
        line += f" (nav_turn_rps not measured: {n_turn} turn legs < {E.TURN_MIN_LEGS}, rpp 1.0 used)"
    return line


def no_run_line(excluded: dict) -> str:
    """쓸 수 있는 판이 없을 때의 판정 줄(3판 아래라 판정 못 함)."""
    why = "; ".join(f"{k}: {v}" for k, v in excluded.items())
    return f"**판정: UNDETERMINED: only 0 usable run(s), the criteria need 3 or more ({why})**"


def parse_run(text):
    name, rest = text.split("=", 1)
    rec, code = rest.rsplit("@", 1)
    return name, Path(rec), Path(code)


def plain_record(rec: Path, work: Path, name: str) -> Path:
    """.gz 기록은 work 아래 풀어 그 길을 준다(저장소에는 gz로 둔다). 아니면 그대로."""
    if rec.suffix != ".gz":
        return rec
    import gzip
    import shutil
    work.mkdir(parents=True, exist_ok=True)
    # 이름은 파일 이름에 쓰지 않는다('b'와 './b'가 한 파일로 풀리지 않게)
    fd, out = tempfile.mkstemp(dir=work, suffix=".jsonl")
    with gzip.open(rec, "rb") as src, open(fd, "wb") as dst:
        shutil.copyfileobj(src, dst)
    return Path(out)


def check_names(runs, refs) -> None:
    """판 이름은 --run · --ref를 통틀어 하나씩이어야 한다(임시 기록 · 표본 열쇠가 이름으로 갈린다)."""
    seen, dup = set(), []
    for name, _, _ in list(runs) + list(refs):
        if name in seen:
            dup.append(name)
        seen.add(name)
    if dup:
        raise SystemExit(f"run names must be unique across --run and --ref: {', '.join(dup)}")


def head_values(rec):
    head = json.loads(rec.open(encoding="utf-8").readline())["params"]
    return {k: head.get(k) for k in E.PROFILE_KEYS}, head["nav_speed_mps"], head["nav_pass_m"]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker", action="store_true")
    ap.add_argument("--name"), ap.add_argument("--record"), ap.add_argument("--code")
    ap.add_argument("--profiles"), ap.add_argument("--out")
    ap.add_argument("--run", action="append", metavar="NAME=RECORD@CODE")
    ap.add_argument("--ref", action="append", default=[], metavar="NAME=RECORD@CODE",
                    help="참고 판(판정에 안 씀): 지금 값의 ETA 오차만 낸다")
    ap.add_argument("--robot-code", required=False)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--label", default="")
    ap.add_argument("--scan", action="store_true")
    a = ap.parse_args()
    if a.worker:
        return worker(a)
    tol_yaml, rps_yaml = read_robot_values(a.robot_code)
    runs = [parse_run(x) for x in a.run]
    ref_runs = [parse_run(x) for x in a.ref]
    check_names(runs, ref_runs)
    tmp = Path(tempfile.mkdtemp(prefix="eta_mppi_"))

    # 1차: 지금 값(기록 params)으로 재생, 재기
    data, excluded, cur, nav_speed, pass_m = {}, {}, None, None, None
    for name, rec, code in runs:
        if not rec.exists():
            excluded[name] = "no record"
            continue
        rec = plain_record(rec, tmp, name)
        c, sp, pm = head_values(rec)
        if cur is None:
            cur, nav_speed, pass_m = c, sp, pm
        elif c != cur or sp != nav_speed or pm != pass_m:
            excluded[name] = f"recorded profile {c} differs from the first run {cur}"
            continue
        same, smp, ends, poses, why = run_worker(name, rec, code, {"current": cur}, tmp)
        if not same:
            excluded[name] = f"replay differs from the record ({why})"
            continue
        data[name] = (rec, code, ends, poses, smp)
    if not data:
        print(no_run_line(excluded))
        return 3
    legs = []
    for name, (_, _, ends, poses, smp) in data.items():
        legs += E.measure_legs(smp, ends, poses, nav_speed, pass_m)
    names = sorted(data)
    prop, why = E.propose(legs, cur, nav_speed, tol_yaml, names)

    fold_prof = {}
    if len(names) >= 3:
        for held in names:
            fp, _ = E.propose([g for g in legs if g["run"] != held], cur, nav_speed, tol_yaml,
                              [n for n in names if n != held])
            fold_prof[held] = fp
    profiles = {"current": cur, "proposed": prop, **{f"fold_{k}": v for k, v in fold_prof.items()}}
    scan = []
    if a.scan:
        for r in E.SCAN_RATIO:
            scan.append(("nav_eta_speed_ratio", r, dict(cur, nav_eta_speed_ratio=r)))
        for w in E.SCAN_RPS:
            scan.append(("nav_turn_rps", w, dict(cur, nav_turn_rps=w)))
        profiles.update({f"scan_{k}_{v}": p for k, v, p in scan})

    # 2차: 모든 프로필로 재생
    samples, ends_all = [], {}
    for name, (rec, code, _, _, _) in data.items():
        same, smp, ends2, _, why2 = run_worker(name, rec, code, profiles, tmp)
        if not same:  # 1차와 같은 코드 · 기록이라 생기면 안 된다
            raise SystemExit(f"{name}: second replay differs ({why2})")
        samples += smp
        ends_all[name] = ends2
    first_t = {}
    for s in samples:
        first_t.setdefault((s["run"], s["robot"], s["order_id"], s["seq"]), s["t"])

    def stats(pname, runs_=None, clean=True, key="pred", first=False, legs_=legs, samples_=samples, ends_=ends_all):
        ok = {(g["run"], g["robot"], g["order_id"], g["seq"]) for g in legs_ if (g["clean"] or not clean)
              and (runs_ is None or g["run"] in runs_)}
        errs = []
        for r in (runs_ or sorted(ends_)):
            pick = [s for s in samples_ if s["run"] == r
                    and (not first or first_t.get((r, s["robot"], s["order_id"], s["seq"])) == s["t"])]
            errs += E.err_list(pick, ends_[r], pname, ok, key)
        return E.summarise(errs)

    clean_legs = [g for g in legs if g["clean"]]
    tl = E.turn_legs(legs)
    r_pool = E.pooled_ratio(clean_legs, nav_speed)
    r_ci = E.boot_ci(clean_legs, lambda L: E.pooled_ratio(L, nav_speed)) if clean_legs else (None, None)
    rd_pool = E.pooled_ratio(clean_legs, nav_speed, "driven_m")
    rps_pool = E.pooled_rps(tl)
    rps_ci = E.boot_ci(tl, E.pooled_rps) if tl else (None, None)
    cur_clean, prop_clean = stats("current"), stats("proposed")
    folds = []
    for held, fp in fold_prof.items():
        folds.append((held, fp, stats("current", [held]), stats(f"fold_{held}", [held])))
    fold_better = sum(1 for _, _, c, p in folds if c and p and p["mae"] < c["mae"])
    base = E.decide(cur, prop, cur_clean, prop_clean, len(names), fold_better, len(folds))
    verdict = verdict_line(base, len(names), len(clean_legs), len(tl))

    fmt = E.fmt

    def vals(p):
        return f"{p['nav_eta_speed_ratio']} / {p['nav_turn_rps']} / {p['nav_goal_tolerance_m']}"

    L = [f"> {a.label}", ""] if a.label else []
    L += ["## 판", "", "| 판 | 관제 코드 | 재생 | nav_goal 조각 | 깨끗한 조각 | 끝 회전 조각(회전 재기) |",
          "|---|---|---|---|---|---|"]
    for name, rec, code in runs:
        if name in excluded:
            L.append(f"| {name} | {code.name} | 뺌: {excluded[name]} | - | - | - |")
            continue
        g = [x for x in legs if x["run"] == name]
        L.append(f"| {name} | {code.name} | same | {len(g)} | {sum(x['clean'] for x in g)} | "
                 f"{sum(1 for x in g if x['stop'])} ({sum(1 for x in tl if x['run'] == name)}) |")
    L += ["", "## 잰 값", "", "| 값 | rpp 값 | 잰 값(모든 판) | 95 % 구간(조각 bootstrap) | 판마다 | 조각 수 | 제안 | 까닭 |",
          "|---|---|---|---|---|---|---|---|"]
    per_r = ", ".join(f"{n}: {fmt(E.pooled_ratio([g for g in clean_legs if g['run'] == n], nav_speed))}" for n in names)
    per_rps = ", ".join(f"{n}: {fmt(E.pooled_rps([g for g in tl if g['run'] == n]))}" for n in names)
    L.append(f"| nav_eta_speed_ratio (ETA 거리 / 움직인 시간) | {cur['nav_eta_speed_ratio']} | {fmt(r_pool)} | "
             f"{fmt(r_ci[0])} ~ {fmt(r_ci[1])} | {per_r} | {len(clean_legs)} | {prop['nav_eta_speed_ratio']} | "
             f"{why['nav_eta_speed_ratio']} |")
    L.append(f"| (참고) 달린 거리 / 움직인 시간 / nav_speed | - | {fmt(rd_pool)} | - | - | {len(clean_legs)} | - | 판정에 안 씀 |")
    L.append(f"| nav_turn_rps (끝 회전 각 / 시간) | {cur['nav_turn_rps']} | {fmt(rps_pool)} | {fmt(rps_ci[0])} ~ {fmt(rps_ci[1])} | "
             f"{per_rps} | {len(tl)} | {prop['nav_turn_rps']} | {why['nav_turn_rps']} |")
    gaps = sorted(g["rot_start_gap_m"] for g in tl if g["rot_start_gap_m"] is not None)
    L.append(f"| nav_goal_tolerance_m | {cur['nav_goal_tolerance_m']} | 로봇 코드 {tol_yaml} | - | - | - | "
             f"{prop['nav_goal_tolerance_m']} | {why['nav_goal_tolerance_m']} |")
    L += ["", f"- nav_speed_mps {nav_speed}, A3g RotationShim rotate_to_heading_angular_vel {rps_yaml}, "
          f"general_goal_checker xy_goal_tolerance {tol_yaml}(로봇 코드 {Path(a.robot_code).name}).",
          f"- (참고) 끝 회전 시작에서 끝난 순간 자리까지 거리 가운데 값: "
          f"{fmt(gaps[len(gaps) // 2] if gaps else None)} m ({len(gaps)} 조각). 판정에 안 씀.",
          f"- 기다림 있는 조각(서 있던 시간 ≥ {E.HOLD_MIN_S} s): {sum(not g['clean'] for g in legs)}개, 빼고 쟀다.", ""]
    L += ["## ETA 오차 (예측 − 실제 조각 끝(SEGMENT_DONE)까지 시간, s, 0.5 s마다 표본)", "",
          "- 판단 ETA: `_eta_left_s(로봇, route, 조각 끝, PASS)`. 판정은 이것의 깨끗한 조각 MAE다.", "",
          "| 프로필 | 값 | 묶음 | 표본 | 평균 오차 | MAE | 90 % 절대 |", "|---|---|---|---|---|---|---|"]
    for pname, label in (("current", "rpp 값"), ("proposed", "제안")):
        pv = profiles[pname]
        rows = [("깨끗한 조각(판정)", stats(pname))]
        rows += [(f"깨끗한 조각, 판 {n}", stats(pname, [n])) for n in names]
        rows += [("깨끗한 조각, 조각 첫 표본(참고)", stats(pname, first=True)),
                 ("nav_goal 전부(참고)", stats(pname, clean=False))]
        for grp, st in rows:
            if st:
                L.append(f"| {label} | {vals(pv)} | {grp} | {st['n']} | {st['bias']:+.3f} | {st['mae']:.3f} | {st['p90']:.3f} |")
    if folds:
        L += ["", "판 하나 빼고 맞추기(나머지 판으로 낸 제안을 뺀 판의 깨끗한 조각에서 잼):", "",
              "| 뺀 판 | 나머지로 낸 값 | rpp 값 MAE | 그 값 MAE |", "|---|---|---|---|"]
        for held, fp, c, p in folds:
            L.append(f"| {held} | {vals(fp)} | {fmt(c and c['mae'])} | {fmt(p and p['mae'])} |")
    if scan:
        L += ["", "참고(판정에 안 씀): 값 하나만 바꾸고 나머지는 rpp 값일 때 판단 ETA의 깨끗한 조각 MAE / 평균 오차(s):", "",
              "| 값 | 바꾼 값 | MAE | 평균 오차 |", "|---|---|---|---|"]
        for k, v, _ in scan:
            st = stats(f"scan_{k}_{v}")
            L.append(f"| {k} | {v} | {fmt(st and st['mae'])} | {fmt(st and st['bias'], '{:+.3f}')} |")

    # 참고 판: 지금 값의 오차만
    refs = []
    for name, rec, code in ref_runs:
        rec = plain_record(rec, tmp, name)
        c, sp, pm = head_values(rec)
        same, smp, ends, poses, why_r = run_worker(name, rec, code, {"current": c}, tmp)
        if not same:
            refs.append((name, code, f"뺌: replay differs ({why_r})", None, None, None))
            continue
        rl = E.measure_legs(smp, ends, poses, sp, pm)
        ends_r = {name: ends}
        st_c = stats("current", [name], legs_=rl, samples_=smp, ends_=ends_r)
        st_a = stats("current", [name], clean=False, legs_=rl, samples_=smp, ends_=ends_r)
        refs.append((name, code, f"same, 조각 {len(rl)}, 깨끗한 {sum(g['clean'] for g in rl)}", vals(c), st_c, st_a))
    if refs:
        L += ["", "## 참고 판(판정에 안 씀): rpp 주행 판에 rpp 값을 대 본 판단 ETA 오차", "",
              "| 판 | 관제 코드 | 재생 | 값 | 묶음 | 표본 | 평균 오차 | MAE | 90 % 절대 |", "|---|---|---|---|---|---|---|---|---|"]
        for name, code, st, v, sc, sa in refs:
            if sc is None and sa is None:
                L.append(f"| {name} | {code.name} | {st} | - | - | - | - | - | - |")
                continue
            for grp, s in (("깨끗한 조각", sc), ("nav_goal 전부", sa)):
                if s:
                    L.append(f"| {name} | {code.name} | {st} | {v} | {grp} | {s['n']} | {s['bias']:+.3f} | "
                             f"{s['mae']:.3f} | {s['p90']:.3f} |")
    L += ["", f"**판정: {verdict}**", ""]
    print("\n".join(L))
    if a.json:
        a.json.write_text(json.dumps({"label": a.label, "excluded": excluded, "current": cur, "proposed": prop,
                                      "why": why, "verdict": verdict, "legs": legs,
                                      "ratio": {"pooled": r_pool, "ci": r_ci, "driven": rd_pool},
                                      "turn": {"pooled": rps_pool, "ci": rps_ci, "legs": len(tl)},
                                      "eta_error": {"current_clean": cur_clean, "proposed_clean": prop_clean},
                                      "folds": [{"held": h, "profile": fp, "current": c, "fold": p}
                                                for h, fp, c, p in folds]},
                                     ensure_ascii=False, indent=1), encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
