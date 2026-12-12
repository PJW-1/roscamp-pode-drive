"""후보 칸 판정(기준 11.5 · 11.6절). v2_chain.sh가 칸이 끝날 때마다 부른다.
지금까지 끝난 그 후보의 칸을 v2_analyze --stage V4s_<x>로 판정한다.
- V4s_d(11.5절): 본 실패나 카트 옆 통과 판 확정 미달이면 1(사슬 멈춤), 아니면 0.
- V4s_e · V4s_f(11.6절, 정한 순서로 돌다 먼저 통과한 후보에서 멈춤): 0을 돌려주고
  본 실패면 그 후보의 남은 칸을, 세 장면 통과면 뒤 후보의 칸을 GATE_SKIP_FILE에 적는다.
  카트 옆 통과 판 미달 · 모름(판정 못 함 → 멈추고 보고)이면 1. 판이 모자란 판정 못 함은 0(뒤 칸을 돈다).
오류(분석 예외 등)는 1이 아닌 다른 값으로 끝난다."""
import json
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import v2_analyze as va  # noqa: E402

ROOT = Path.home() / "gz_runs" / "mppi_v2_2026-12-09" / "sim"
OUT = Path.home() / "gz_runs" / "mppi_v2_2026-12-09" / "gate"
ORDER = ["V4s_e", "V4s_f"]  # 11.6절 후보 순서


def stage_of(cell):
    for stage in va.CAND_STAGES:
        if cell in va.STAGE_CELLS[stage]:
            return stage
    return None


def verdict(summary, stage) -> str:
    """'fail' 본 실패, 'stop' 판정 못 함 → 멈추고 보고, 'pass' 세 장면 통과, 'go' 아직 모름."""
    res = summary["verdict"]["stage"]
    j = summary["verdict"]["cands"].get(va.CAND_STAGES[stage][0])
    if j is not None and j["failed"]:
        return "fail"
    if res.get("stop"):
        return "stop"
    if res.get("pick") == va.CAND_STAGES[stage][0]:
        return "pass"
    return "go"


def settle(stage, cell, v) -> str:
    """마지막 장면까지 돌았는데 모르면 다음 후보로 가지 않고 멈추고 보고(보충 판은 사용자와)."""
    return "stop" if v == "go" and cell == va.STAGE_CELLS[stage][-1] else v


def decide(summary, stage="V4s_d") -> int:
    """V4s_d용(11.5절): 멈추면 1."""
    return 1 if verdict(summary, stage) in ("fail", "stop") else 0


def to_skip(stage, cell, v) -> list:
    if v == "fail":
        order = va.STAGE_CELLS[stage]
        return order[order.index(cell) + 1:]
    if v == "pass" and stage in ORDER:
        return [c for s in ORDER[ORDER.index(stage) + 1:] for c in va.STAGE_CELLS[s]]
    return []


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    stage = stage_of(args[0]) if len(args) == 1 else None
    if stage is None:
        print(f"usage: v2_gate.py <{'|'.join(c for s in va.CAND_STAGES for c in va.STAGE_CELLS[s])}>", file=sys.stderr)
        return 2
    order = va.STAGE_CELLS[stage]
    done = order[: order.index(args[0]) + 1]
    out = OUT / args[0]
    va.main(["--root", str(ROOT), "--stage", stage, "--cells", *done, "--out", str(out)])
    summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    v = verdict(summary, stage)
    if stage == "V4s_d":
        rc = decide(summary, stage)
        print(f"gate {args[0]}: {summary['verdict']['headline']} → {'멈춤' if rc else '다음 칸'}")
        return rc
    skip_file = os.environ.get("GATE_SKIP_FILE")
    if not skip_file:
        print("GATE_SKIP_FILE이 없다", file=sys.stderr)
        return 3
    v = settle(stage, args[0], v)
    skip = to_skip(stage, args[0], v)
    if skip:
        with open(skip_file, "a", encoding="utf-8") as f:
            f.write("".join(c + "\n" for c in skip))
    what = {"fail": "후보 미달 → 남은 칸 건너뜀, 다음 후보", "pass": "후보 통과 → 뒤 후보 건너뜀",
            "stop": "판정 못 함 → 멈추고 보고", "go": "다음 칸"}[v]
    print(f"gate {args[0]}: {summary['verdict']['headline']} → {what}" + (f" (건너뜀 {' '.join(skip)})" if skip else ""))
    return 1 if v == "stop" else 0


if __name__ == "__main__":
    sys.exit(main())
