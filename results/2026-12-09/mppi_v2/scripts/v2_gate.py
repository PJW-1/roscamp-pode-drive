"""A3d 칸 판정(기준 11.5절). v2_chain.sh가 칸이 끝날 때마다 부른다: 0 = 뒤 칸을 돈다, 1 = 멈춘다.
지금까지 끝난 칸(순서대로)을 v2_analyze --stage V4s_d로 판정하고, 본 실패나 카트 옆 통과 판 확정 미달이면 멈춘다.
판정 못 함(판이 모자람 등)은 멈추지 않는다(보충 칸은 끝난 뒤)."""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import v2_analyze as va  # noqa: E402

ROOT = Path.home() / "gz_runs" / "mppi_v2_2026-12-09" / "sim"
OUT = Path.home() / "gz_runs" / "mppi_v2_2026-12-09" / "gate"


def decide(summary) -> int:
    res = summary["verdict"]["stage"]
    j = summary["verdict"]["cands"].get(va.V4SD_MAIN)
    if res.get("stop") or (j is not None and j["failed"]):
        return 1
    return 0


def main(argv=None):
    args = sys.argv[1:] if argv is None else argv
    order = va.STAGE_CELLS["V4s_d"]
    if len(args) != 1 or args[0] not in order:
        print(f"usage: v2_gate.py <{'|'.join(order)}>", file=sys.stderr)
        return 2
    done = order[: order.index(args[0]) + 1]
    out = OUT / args[0]
    va.main(["--root", str(ROOT), "--stage", "V4s_d", "--cells", *done, "--out", str(out)])
    summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    rc = decide(summary)
    print(f"gate {args[0]}: {summary['verdict']['headline']} → {'멈춤' if rc else '다음 칸'}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
