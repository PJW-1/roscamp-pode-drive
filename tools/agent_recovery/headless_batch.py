"""머리 없는 묶음 시험: 고장 장면마다 관제 + 에이전트 경로 전체를 여러 판 잇달아 돌리고(기억 파일 하나를 이어 씀),
같은 장면을 룰 복구만으로도 한 판 돌려 결과를 견준다.

    PYTHONPATH=pc/fleet_core:pc/fleet_core/test ~/.venvs/agent-recovery/bin/python \\
        tools/agent_recovery/headless_batch.py [--runs 6] [--workers 4] [--scenes F1 F2 ...] [--real]

기본은 가짜 모델(agent_fake=True, 네트워크 없음): 배관과 "두 판에서 성공한 방법은 LLM 없이 바로 쓴다"는 기억이
판이 쌓일수록 호출을 줄이는지 본다. 가짜 응답: 성능 아님. --real은 진짜 모델(.env 키가 있을 때만).
판마다: 맡았나, 판단 출처(llm/fake/memory)별 수, 모델 요청 수, 넘김과 사유, 세계 시간 120 s 안에 풀렸나와 걸린 시간,
닿음(하네스에는 닿음 판정이 없어 로봇 몸 가장자리와 것 · 다른 로봇 사이 가장 가까운 거리를 걸음마다 잰다, 음수 = 겹침).
"""
from __future__ import annotations

import argparse
import json
import logging
import re
import sys
import tempfile
import time
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT / "pc/fleet_core", ROOT / "pc/fleet_core/test", ROOT / "tools/agent_recovery"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from fleet_core.agent_recovery import contract as c  # noqa: E402

logging.getLogger("fleet_core.fleet_map.fleet_map").setLevel(logging.ERROR)  # d2 지도의 알려진 경고 열두 줄(판마다)

FAKE_LABEL = "가짜 응답: 성능 아님"
NO_KEY = "no ANTHROPIC_API_KEY (.env or environment); nothing sent"


def _at(world, code, robot):
    """그 사건이 처음 난 세계 시각(하네스 log에서 읽는다)."""
    for line in world.log:
        parts = line.split()
        if len(parts) >= 3 and parts[1] == robot and parts[2] == f"{code}:":
            return float(parts[0])
    return None


def run_one(scene: str, mode: str, run_index: int, memory_path: str, args, env_dir: str) -> dict:
    """장면 한 판. mode: agent | rule."""
    import agent_scenes as scenes
    from test_agent_watch import on

    if mode == "agent":
        params = on(agent_fake=not args.real, agent_env_dir=str(ROOT) if args.real else env_dir,
                    agent_memory_path=memory_path, agent_run_id=f"{scene}-r{run_index}", agent_model=args.model,
                    agent_timeout_s=args.timeout)
    else:
        params = on(agent_recovery=False)
    t0 = time.monotonic()
    built = scenes.build(scene, params)
    world, spec = built.world, built.spec
    robot = spec.robot
    try:
        t_done = None
        if built.call:
            if world.run_until(lambda: world.result_of(built.call) is not None, scenes.TIME_LIMIT_S - world.now):
                t_done = round(world.now, 1)  # 결과가 닿은 걸음 직후
        else:
            world.run(scenes.TIME_LIMIT_S - world.now)
        book = world.traffic.__dict__.get("_agent_bk")
        usage = book.runner.usage() if book is not None and book.runner is not None else {}
    finally:
        world.traffic.close_agent()
    result = world.result_of(built.call) if built.call else None
    trig = _at(world, c.EV_TRIGGER, robot)
    decisions = Counter(e.detail.split()[0] for e in world.events if e.code == c.EV_DECISION and e.robot == robot)
    handoffs = [e.detail.split(":")[0] for e in world.events if e.code == c.EV_HANDOFF and e.robot == robot]
    acts = [" ".join(e.detail.split()[:2]) for e in world.events if e.code == c.EV_ACT and e.robot == robot
            and "does not fit" not in e.detail]  # "출처 도구"
    rec = {
        "scene": scene, "mode": mode, "run": run_index, "run_id": f"{scene}-r{run_index}" if mode == "agent" else "",
        "robot": robot, "triggers": sum(e.code == c.EV_TRIGGER and e.robot == robot for e in world.events),
        "first_trigger_s": trig, "decisions": dict(decisions),
        "llm_calls": int(usage.get("calls", 0)), "fake_calls": int(usage.get("fake_calls", 0)),
        "cost_usd": float(usage.get("cost_usd", 0.0)),
        "acts": acts, "solved_events": sum(e.code == c.EV_SOLVED and e.robot == robot for e in world.events),
        "retries": sum(e.code == c.EV_RETRY and e.robot == robot for e in world.events),
        "released": sum(e.code == c.EV_RELEASED and e.robot == robot for e in world.events),
        "handoffs": handoffs,
        "rule_codes": sorted({e.code for e in world.events if e.robot == robot and e.code in RULE_CODES}),
        "result": None if result is None else ("success" if result.success else f"fail: {result.reason}"),
        "t_end_s": round(world.now, 1), "t_done_s": t_done,
        "solved": bool(result is not None and result.success and t_done is not None
                       and t_done <= scenes.TIME_LIMIT_S),
        # 두 방식 모두 장면 시작(고장이 놓인 때)부터 잰다
        "time_to_solve_s": t_done if t_done is not None and result.success else None,
        "min_gap_m": round(world.min_gap, 3), "min_gap_at": world.min_gap_at, "contact": world.min_gap < 0.0,
        "near_stops": {who: sum(n for (w, _), n in world.near_stops.items() if w == who) for who in ("agent", "rule")},
        "near_stops_by": {f"{w}:{what}": n for (w, what), n in sorted(world.near_stops.items())},
        "harness_problems": len(world.problems), "wall_s": round(time.monotonic() - t0, 1),
    }
    if scene == "F3":
        rec["cleaner_rule_codes"] = sorted({e.code for e in world.events if e.robot == robot
                                            and e.code.startswith(("CLEAN_", "BLOCKED"))})
        rec["cleaner_lines_done"] = _lines(world, "CLEAN_LINE_DONE", robot)
        rec["cleaner_lines_skipped"] = _lines(world, "CLEAN_LINE_SKIPPED", robot)
        line = getattr(world, "dropped", (None,))[0]  # 상자를 놓은 줄
        rec["blocked_line"] = line
        rec["agent_target"] = False  # 청소 로봇은 에이전트가 맡지 않는다: 견줌에서 빼고 룰 결과만 적는다
        rec["result"], rec["solved"] = f3_result(line, rec["cleaner_lines_done"], rec["cleaner_lines_skipped"],
                                                 rec["triggers"])
    if not args.real and mode == "agent":
        rec["label"] = FAKE_LABEL
    return rec


def f3_result(line, done, skipped, triggers: int) -> tuple:
    """F3 풀림 = 상자를 놓은 그 줄을 청소함(다른 줄만 청소했으면 풀린 것이 아니다).
    (결과, 풀림): cleaned / skipped(그 줄을 건너뜀) / not cleaned(아직)."""
    cleaned = line is not None and line in done
    result = "cleaned" if cleaned else "skipped" if line is not None and line in skipped else "not cleaned"
    return result, triggers == 0 and cleaned


def _lines(world, code, robot) -> list:
    """청소 줄 사건("line k ...")의 줄 번호들(가장자리 줄 "edge k"는 뺀다)."""
    out = []
    for e in world.events:
        m = re.match(r"line (\d+) ", e.detail) if e.code == code and e.robot == robot else None
        if m:
            out.append(int(m.group(1)))
    return out


RULE_CODES = ("GOAL_STALLED", "GOAL_RETRY", "ZONE_MARKED_BLOCKED", "REROUTE", "BLOCKED_WAIT", "HALL_YIELD",
              "NO_START", "GOAL_FAILED", "DISPATCH_FAILED")


def run_chain(scene: str, args, out_dir: str) -> list:
    """한 장면의 판 사슬(기억 파일 하나) + 룰만 한 판."""
    memory = Path(out_dir) / "memory" / f"{scene}.jsonl"
    memory.parent.mkdir(parents=True, exist_ok=True)
    if memory.exists():
        memory.unlink()
    recs = []
    with tempfile.TemporaryDirectory() as env_dir:  # 가짜 판: .env 없는 빈 폴더
        for i in range(1, args.runs + 1):
            recs.append(run_one(scene, "agent", i, str(memory), args, env_dir))
            print(_line(recs[-1]), flush=True)
        recs.append(run_one(scene, "rule", 0, "", args, env_dir))
        print(_line(recs[-1]), flush=True)
    return recs


def _line(r: dict) -> str:
    return (f"{r['scene']} {r['mode']} #{r['run']}: triggers {r['triggers']} decisions {r['decisions']} "
            f"calls {r['llm_calls']} handoffs {r['handoffs']} solved {r['solved']} t {r['t_done_s']} "
            f"gap {r['min_gap_m']} near_stops {r['near_stops']} wall {r['wall_s']} s")


def table_md(recs: list, meta: dict) -> str:
    fake = not meta["real"]
    out = [f"# 머리 없는 묶음 시험 ({meta['started']})", ""]
    if fake:
        out += [f"**{FAKE_LABEL}** — 에이전트 판은 FakeModel(네트워크 없음)의 결정적 답이다. 배관과 기억이 LLM 호출을 "
                "줄이는지만 본다.", ""]
    out += [f"- runs {meta['runs']} per scene (memory file shared within a scene), + 1 rule-only run; "
            f"time limit {meta['time_limit_s']} s simulated; model `{meta['model']}`; commit `{meta['commit']}`", ""]
    scenes = sorted({r["scene"] for r in recs})
    runs = sorted({r["run"] for r in recs if r["mode"] == "agent"})
    out += ["## 판 순서 대 LLM 호출 · 근접 정지" + (f" — {FAKE_LABEL}" if fake else ""), "",
            "칸 = `요청 수 / 근접 정지(에이전트 goal 걸음)`. 룰 줄은 룰만 판의 근접 정지(룰 goal 걸음).", "",
            "| 판 | " + " | ".join(scenes) + " | 합계 |", "|---|" + "---|" * (len(scenes) + 1)]

    def pick(s, i, mode):
        return next((r for r in recs if r["scene"] == s and r["run"] == i and r["mode"] == mode), None)
    for i in runs:
        rs = [pick(s, i, "agent") for s in scenes]
        calls = [r["llm_calls"] if r else 0 for r in rs]
        stops = [r["near_stops"]["agent"] if r else 0 for r in rs]
        out.append(f"| {i} | " + " | ".join(f"{a} / {b}" for a, b in zip(calls, stops, strict=True))
                   + f" | {sum(calls)} / {sum(stops)} |")
    rule = [pick(s, 0, "rule") for s in scenes]
    rule_stops = [r["near_stops"]["rule"] if r else 0 for r in rule]
    out.append("| 룰만 | " + " | ".join(f"- / {v}" for v in rule_stops) + f" | - / {sum(rule_stops)} |")
    mem = [sum(next((r["decisions"].get(c.FROM_MEMORY, 0) for r in recs if r["scene"] == s and r["run"] == i
                     and r["mode"] == "agent"), 0) for s in scenes) for i in runs]
    out += ["", "기억에서 바로 쓴 판단 수(판별 합): " + ", ".join(f"{i}판 {m}" for i, m in zip(runs, mem, strict=True)), ""]
    out += ["## 장면별", "", "| 장면 | 방식 | 판 | 맡음 | 판단(출처: 수) | 요청 | 넘김 | 풀림(사건) | 결과 | 풀림 | 걸린 s | "
            "가장 가까움 m | 닿음 | 근접 정지(에이전트/룰) |", "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for s in scenes:
        for r in sorted((r for r in recs if r["scene"] == s), key=lambda r: (r["mode"] != "agent", r["run"])):
            dec = ", ".join(f"{k}: {v}" for k, v in sorted(r["decisions"].items())) or "-"
            mode = r["mode"] + (" (가짜)" if fake and r["mode"] == "agent" else "")
            if r.get("agent_target") is False:
                mode += ", 에이전트 대상 아님"
            out.append(f"| {s} | {mode} | {r['run'] or '-'} | {r['triggers']} | {dec} | {r['llm_calls']} | "
                       f"{', '.join(r['handoffs']) or '-'} | {r['solved_events']} | {r['result'] or '-'} | "
                       f"{'예' if r['solved'] else '아니오'} | "
                       f"{r['time_to_solve_s'] if r['time_to_solve_s'] is not None else '-'} | {r['min_gap_m']} | "
                       f"{'예' if r['contact'] else '아니오'} | {r['near_stops']['agent']}/{r['near_stops']['rule']} |")
    out += ["", "- 걸린 s: 두 방식 모두 장면 시작(고장이 놓인 때. F6 뒤 상자 · P1 사람은 장면 중에 놓인다)부터 호출 결과 "
            "성공까지 세계 시간.",
            "- F3(에이전트 대상 아님): 청소 로봇은 에이전트가 맡지 않는다. 상자를 놓은 그 줄을 청소해야 풀림(cleaned), "
            "건너뛰었으면 skipped, 아직이면 not cleaned.",
            "- 근접 정지: 세계가 막은 걸음 수(0.1 s 걸음, 것 · 진열대 · 벽). 막힌 걸음은 닿음으로 적히지 않으므로 "
            "실물이었다면 닿았을(또는 정지 거리 0.05 m 안으로 들어갔을) 명령은 이 수로 본다. 그 걸음 때 로봇의 관제 goal이 "
            "에이전트 행동이면 에이전트, 아니면(원래 길 · 룰 복구) 룰로 센다.",
            "- 가장 가까움: 로봇 몸 가장자리와 상자 · 사람 · 다른 로봇 가장자리 · 진열대 · 경기장 벽(하네스는 로봇을 것 앞 0.05 m에서, 진열대 · 벽은 겹치기 전에 세운다. 음수면 겹침 = 닿음)."]
    if fake:
        out += ["", f"**{FAKE_LABEL}**"]
    return "\n".join(out) + "\n"


def main(argv=None) -> int:
    import agent_scenes as scenes
    from fleet_core.common.params import FleetParams
    from llm_judge import git_sha

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scenes", nargs="*", default=list(scenes.NAMES))
    ap.add_argument("--runs", type=int, default=6)
    ap.add_argument("--workers", type=int, default=1)
    ap.add_argument("--real", action="store_true", help="real model (needs ANTHROPIC_API_KEY in .env)")
    ap.add_argument("--model", default="claude-opus-5-6")
    ap.add_argument("--timeout", type=float, default=FleetParams.agent_timeout_s)
    ap.add_argument("--out", default="")
    args = ap.parse_args(argv)
    if args.real:
        from fleet_core.agent_recovery.advisor import load_env
        if not load_env(ROOT):
            print(NO_KEY)
            return 1
    started = time.strftime("%Y-%m-%d %H:%M:%S")
    out = Path(args.out) if args.out else ROOT / "results/2026-12-22/agent_headless" / \
        f"{'real_' + args.model if args.real else 'fake'}_runs{args.runs}_{time.strftime('%Y%m%d-%H%M%S')}"
    out.mkdir(parents=True, exist_ok=True)
    recs = []
    if args.workers > 1:
        with ProcessPoolExecutor(max_workers=args.workers) as pool:
            for chain in pool.map(run_chain, args.scenes, [args] * len(args.scenes), [str(out)] * len(args.scenes)):
                recs.extend(chain)
    else:
        for scene in args.scenes:
            recs.extend(run_chain(scene, args, str(out)))
    meta = {"started": started, "real": args.real, "model": args.model if args.real else "fake", "runs": args.runs,
            "workers": args.workers, "time_limit_s": scenes.TIME_LIMIT_S, "commit": git_sha(), "scenes": args.scenes}
    with (out / "runs.jsonl").open("w", encoding="utf-8") as f:
        for r in recs:
            f.write(json.dumps(r, ensure_ascii=False, default=str) + "\n")
    (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
    md = table_md(recs, meta)
    (out / "table.md").write_text(md, encoding="utf-8")
    print(md)
    print(f"written {out.relative_to(ROOT) if out.is_relative_to(ROOT) else out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
