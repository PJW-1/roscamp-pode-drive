#!/usr/bin/env python3
"""H4 켬에서 달라진 값이 어느 쪽에서 오는지 가르는 측정용 스크립트(코드는 바꾸지 않고 실행 중에만 바꾼다).

쓰는 법: python3 decompose.py <band|base|first1> <cleaner_defer_sweep.py 인자...>
  band   띠만 실제 경로로 그린다(base 선은 곧은 선)
  base   base 선만 실제 경로로 그린다(띠는 곧은 선)
  first1 띠 · base 모두 실제 경로지만, 띠에서 통째로 남기는 첫 구간은 경로의 첫 점까지만
"""
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
for sub in ("tools", "pc/fleet_core", "sim/fake_robots"):
    sys.path.insert(0, str(REPO / sub))

import cleaner_defer_sweep as sweep  # noqa: E402
from fleet_core.traffic.zone.cleaning import Cleaning  # noqa: E402
from fleet_core.traffic.zone.order_answers import OrderAnswers  # noqa: E402


def _mute(name: str) -> None:
    """이 함수 안에서는 보고받은 경로가 없는 것처럼 보이게 한다."""
    real = getattr(Cleaning, name)

    def muted(self, *args, **kwargs):
        before = getattr(self, "_h4_mute", False)
        self._h4_mute = True
        try:
            return real(self, *args, **kwargs)
        finally:
            self._h4_mute = before

    setattr(Cleaning, name, muted)


def main() -> int:
    variant, argv = sys.argv[1], sys.argv[2:]
    plan = OrderAnswers._nav_plan
    OrderAnswers._nav_plan = lambda self, m: None if getattr(self, "_h4_mute", False) else plan(self, m)
    if variant == "band":
        _mute("_base_near")
        _mute("_base_points")
    elif variant == "base":
        _mute("_clean_way")
    elif variant == "first1":
        way = Cleaning._clean_way

        def first_point_only(self, other, full=False):
            out = way(self, other, full)
            return None if out is None else (out[0], 1)

        Cleaning._clean_way = first_point_only
    else:
        raise SystemExit(f"unknown variant {variant}")
    return sweep.main([*argv, "--set", "clean_band_from_plan=true"])


if __name__ == "__main__":
    raise SystemExit(main())
