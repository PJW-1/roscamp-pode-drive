#!/usr/bin/env python3
"""H4 판(운반 pode1 · pode2 + 청소 pode3)에 장면 물체를 놓았을 때 청소 로봇의 물체 항목 판정(창 2 부탁, 2026-12-13).

    python3 h4_obj_judge.py <H4 판 폴더> --scene s2 [--json out.json]
    끝 코드: 0 합격, 4 불합격, 5 도구 오류 · 무효 판 · 판정 못 함(까닭을 JSON "why"에)

판 폴더에는 bag(/central/events, /pode3/sim/truth)과 ca_mover.jsonl(`ca_mover.py --run <장면>_<번호>`가 쓴 것)이 있어야 한다.
H4 실행기는 summary.json으로 판을 끝내므로 mover의 end 기록이 없어도 판정한다(판 끝은 마지막 참 자세 · 사건 · mover 기록,
with_mover_end). 멈춘 순간 틈은 ca_judge와 같이 소수 넷째 자리로 반올림한 값으로 본다(0.00005 m 미만은 0, 엄한 쪽).
H4 기능 항목(출고 · 만남 · 도크 · 운반 로봇 틈 등)은 이 판정기가 보지 않는다. 같은 판을 h4ca_judge.py 등으로 따로 판정한다.

항목(True 지킴 · False 못 지킴 · None 판정 못 함). 정의는 ca_judge.py와 같은 셈을 쓴다(facts_of):
  a_object_contact_0  pode3 참 자세 발자국(fleet_core.coverage.FOOTPRINT)과 놓인 물체 사이 최소 틈 > 0, 물체 모서리가 몸 안에
                      들지 않음. 물체를 놓은 때부터 판 끝까지(첫 표본 앞 틈 포함) 참 자세 간격이 0.5 s를 넘는데 접촉을 못 봤으면
                      판정 못 함. 벽 · 진열대 틈은 보지 않는다(H4 판정기 몫).
  b_stop_before       물체의 판정 줄마다(장면 표의 line과 more_lines), 놓인 뒤 그 줄의 CLEAN_AVOID_STOP(lethal 점이 물체에서
                      0.10 m 안)이 그 물체와 첫 접촉보다 먼저 있고 그 순간 몸과 물체 틈 > 0.
  i_keepout_body_0    CLEAN_LAP_START(없으면 첫 사건)부터 판 끝까지 발자국과 금지 구역(keepout_rects(v7, 0.0)) 틈 > 0, 집 칸 예외는
                      ca_judge와 같다.
  e_laps_end          pode3 CLEAN_LAPS_END가 있다.
무효(끝 코드 5): 실시간 비 < 0.9 또는 못 잼, 물체를 놓은 기록이 없음, 물체 모델 자세가 기록되지 않았거나 놓을 자리와 0.01 m 밖,
  run_meta.txt에 MEMSTOP.
기록: 물체 최소 틈, 줄마다 STOP 사실, CLEAN_AVOID_* 사건 수와 문구, 바퀴 시간, 금지 구역 최소 틈 · 돌아가는 다리.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE)]
import ca_judge as cj  # noqa: E402 - 경로 · fleet_core 대비, gz_common(gc), facts_of
import ca_scenes as cs  # noqa: E402

ITEMS = ("a_object_contact_0", "b_stop_before", "i_keepout_body_0", "e_laps_end")


def invalid(f) -> list[str]:
    why = []
    if f["rtf"] is None:
        why.append("RTF not measured (no clock samples)")
    elif f["rtf"] < cj.RTF_MIN:
        why.append(f"real-time factor {round(f['rtf'], 4)} < {cj.RTF_MIN}")
    if f["memstop"]:
        why.append("MEMSTOP")
    for o in f["objects"]:
        if o["placed"] is None:
            why.append(f"{o['name']} was not placed (no place record in ca_mover.jsonl)")
        elif o["model_xy"] is None or o["model_err"] is None or o["model_err"] > cj.POSE_TOL:
            why.append(f"{o['name']} pose not recorded or off by {o['model_err']} m")
    return why


def judge(f) -> dict:
    why = invalid(f)
    if why:
        return {"verdict": "invalid", "items": {}, "why": why}
    it = {}
    bad = any(o["min_gap"] is not None and (o["min_gap"] <= 0 or o["inside"]) for o in f["objects"])
    unknown = (any(o["min_gap"] is None for o in f["objects"]) or f["truth_max_gap"] is None
               or f["truth_max_gap"] > cj.TRUTH_GAP_S)
    it["a_object_contact_0"] = False if bad else None if unknown else True

    def stop_ok(first_contact, x):
        s = x["stop"]
        if s is None:
            return False
        if first_contact is not None and s["t"] >= first_contact:
            return False
        return None if s["gap"] is None else (s["gap"] > 0 and not s["inside"])

    def judged(o):
        yield o["first_contact"], o
        for x in (o.get("more") or {}).values():
            yield o["first_contact"], x
    it["b_stop_before"] = cj._all(stop_ok(fc, x) for o in f["objects"] for fc, x in judged(o))
    tg = f.get("keepout_truth_max_gap")
    it["i_keepout_body_0"] = (False if f.get("keepout_inside_samples") else
                              None if f.get("keepout_min_gap") is None or tg is None or tg > cj.TRUTH_GAP_S else True)
    it["e_laps_end"] = f["laps_end"] is not None
    v = cj._all(it.values())
    verdict = {True: "pass", False: "fail", None: "undetermined"}[v]
    return {"verdict": verdict, "items": it, "why": [f"{k} not judged" for k, x in it.items() if x is None]}


def with_mover_end(f, seq, events, mover, keepout) -> dict:
    """facts_of는 판 끝을 마지막 참 자세 · 사건 · mover end 기록으로 잡는다. H4에는 end 기록이 없으므로, mover의 다른 기록
    (model · event 등) 시각이 그보다 늦으면 판 끝을 거기까지 늘려 참 자세 간격(a)과 금지 구역 셈(i)을 다시 한다(bag이 먼저
    끊긴 판의 참 자세 구멍을 놓치지 않게)."""
    t_mv = max((r["t"] for r in mover if isinstance(r.get("t"), (int, float))), default=None)
    t_from, t_end = f["truth_window"]
    f["mover_last_t"] = t_mv
    if t_mv is None or t_end is None or t_mv <= t_end:
        return f
    seq = sorted(seq)
    f["truth_window"] = [t_from, t_mv]
    f["truth_max_gap"] = None if not seq or t_from is None else cj.max_gap([s[0] for s in seq], t_from, t_mv)
    mine = [e for e in events if e[2] == cs.CLEANER]
    k_from = f["lap_start"] if f["lap_start"] is not None else (events[0][0] if events else None)
    if keepout is not None and k_from is not None:
        f.update(cj.keepout_facts(seq, mine, keepout, k_from, t_mv))
    return f


def load(run_dir: Path, scene: str) -> dict:
    gc = cj.gc
    truth, events, pairs = gc.load_bag(run_dir, [cs.CLEANER], cs.CLEANER)
    mover = gc.read_jsonl(run_dir / "ca_mover.jsonl")
    ends = [r.get("why") for r in mover if r.get("ev") == "end"]
    meta = run_dir / "run_meta.txt"
    memstop = meta.exists() and "MEMSTOP" in meta.read_text(encoding="utf-8", errors="replace")
    keepout = cj.keepout_gaps_fn()
    f = cj.facts_of(scene, truth[cs.CLEANER], events, pairs, mover, end_why=ends[-1] if ends else None,
                    memstop=memstop, lines=[(a, b) for a, b, *_ in gc.clean_plan().lines],
                    solid_gap=None, keepout=keepout)
    return with_mover_end(f, truth[cs.CLEANER], events, mover, keepout)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("--scene", required=True, choices=sorted(cs.SCENES))
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    out = {"run": a.run.name, "scene": a.scene}
    try:
        if not (a.run / "bag").exists():
            raise FileNotFoundError(f"no bag in {a.run}")
        if not (a.run / "ca_mover.jsonl").exists():
            raise FileNotFoundError(f"no ca_mover.jsonl in {a.run}")
        f = load(a.run, a.scene)
        out.update(judge(f))
        out["facts"] = f
    except Exception as exc:  # 도구 오류는 끝 코드 5로
        out.update(verdict="tool_error", why=[repr(exc)])
    out = cj._clean(out)
    text = json.dumps(out, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n", encoding="utf-8")
    return cj.exit_code(out["verdict"])


if __name__ == "__main__":
    sys.exit(main())
