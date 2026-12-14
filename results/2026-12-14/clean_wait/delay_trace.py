"""헤드리스 판 하나(cleaner_defer_sweep와 같은 틀)를 돌려 운반 로봇의 주문 끝 시각과 기다림 · 비키기 사건, 청소 로봇의 ① · ② 사건을 시각순으로 찍는다.

    python3 delay_trace.py SEED [KEY=VALUE ...]
"""
from __future__ import annotations

import sys
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import cleaner_defer_sweep as S  # noqa: E402
from fake_robots.world.world import ZoneWorld  # noqa: E402

KEEP = ("BLOCKED", "YIELD", "WAIT", "QUEUED", "CLEAN_LINE_AHEAD", "CLEAN_LINE_SKIPPED", "ZONE_WAIT", "STALL", "RETRY", "SHIPPED", "BACKUP", "CLEAN_HOME")


def main(seed: int, sets: list[str]) -> None:
    extra = {k: yaml.safe_load(v) for k, v in (s.split("=", 1) for s in sets)}
    w = ZoneWorld(layout="v7", seed=seed, robots={**S.TRANSPORTS, S.CLEANER: "P-1"}, overrides=extra, cleaners=(S.CLEANER,))
    end = None
    while w.t < S.LIMIT_S:
        w.step()
        if end is None and w.orders_done():
            end = w.t
            break
    print(f"seed {seed} {extra}: 주문 끝 {end}")
    for t, e in w.events:
        if any(k in e.code for k in KEEP):
            print(f"  {t:6.1f} {e.robot:<6} {e.code:<22} {e.detail[:120]}")


if __name__ == "__main__":
    main(int(sys.argv[1]), sys.argv[2:])
