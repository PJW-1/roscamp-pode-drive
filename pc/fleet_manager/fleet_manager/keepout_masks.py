# ---- 움직이는 keepout 마스크(keepout_dynamic): 로봇마다 쥔 구역을 연 마스크, 쥔 구역이 바뀔 때만 ----
from __future__ import annotations

from collections.abc import Callable, Iterable
from pathlib import Path

import yaml
from fleet_core.fleet_map.keepout import mask, occupancy, pgm_size


class KeepoutMasks:
    """정적 마스크 yaml(map_server 형식)의 크기 · 해상도 · 원점으로 로봇마다 마스크를 만든다."""

    def __init__(self, site, mask_yaml: str, robots: Iterable[str]):
        source = Path(mask_yaml)
        info = yaml.safe_load(source.read_text(encoding="utf-8"))
        self.width, self.height = pgm_size((source.parent / info["image"]).read_bytes())
        self.resolution = float(info["resolution"])
        self.origin = (float(info["origin"][0]), float(info["origin"][1]))
        self._site = site
        self._robots = list(robots)
        self._sent: dict[str, frozenset] = {}
        self._grids: dict[frozenset, list[int]] = {}

    def data(self, held: frozenset) -> list[int]:
        if held not in self._grids:
            self._grids[held] = occupancy(mask(self._site, self.width, self.height,
                                               self.resolution, self.origin, held=held))
        return self._grids[held]

    # 처음과 쥔 구역이 바뀐 로봇만: 로봇 -> (쥔 구역, OccupancyGrid data)
    def changed(self, held_by: Callable[[str], Iterable[str]]) -> dict[str, tuple]:
        out = {}
        for robot in self._robots:
            held = frozenset(held_by(robot))
            if self._sent.get(robot) != held:
                self._sent[robot] = held
                out[robot] = (held, self.data(held))
        return out
