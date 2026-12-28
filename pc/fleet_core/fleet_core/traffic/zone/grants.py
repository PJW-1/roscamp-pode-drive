# ---- 구역과 노드 허락 기록 ----
from __future__ import annotations

from fleet_core.fleet_map import LANE


# ---- 허락 기록 초기화 ----
class ZoneGrants:
    def __init__(self, site, clock, follow_gap_s: float = 0.0):
        self._site = site
        self._clock = clock
        self._gap = follow_gap_s
        self._holders: dict[str, dict[str, float]] = {zone: {} for zone in site.zones}
        self._nodes: dict[str, str] = dict.fromkeys(site.nodes, "")
        self._claims: dict[str, str] = {}  # 앞 로봇이 놓는 대로 받기로 한 노드(outbound_express)
        self._direction: dict[str, str] = {}
        self._held: dict[str, list[str]] = {}
        self._held_nodes: dict[str, list[str]] = {}
        self._waiting: dict[str, tuple[str, ...]] = {}

    # ---- 구역과 노드를 막는 다른 로봇 찾기 ----
    def blockers(self, robot: str, zones=(), nodes=(), lanes=None) -> dict[str, tuple[str, ...]]:
        found: dict[str, tuple[str, ...]] = {}
        for zone in zones:
            others = self._others_in_the_way(robot, zone, (lanes or {}).get(zone))
            if others:
                found[zone] = others
        for node in nodes:
            holder = self._nodes[node]
            if holder and holder != robot and self._claims.get(node) != robot:
                found[node] = (holder,)
        return found

    def _others_in_the_way(self, robot: str, zone: str, direction) -> tuple[str, ...]:
        holders = self._holders[zone]
        if robot in holders:
            return ()
        spec = self._site.zones[zone]
        if spec.kind == LANE:
            if direction is None:
                raise ValueError(f"lane zone {zone} needs a direction")
            if not holders:
                return ()
            if self._direction.get(zone) != direction or len(holders) >= spec.capacity:
                return tuple(holders)
            last = max(holders, key=holders.get)
            return (last,) if self._clock() - holders[last] < self._gap else ()
        return tuple(holders) if len(holders) >= spec.capacity else ()

    # ---- 구역과 노드 잡기 ----
    def take(self, robot: str, zones=(), nodes=(), lanes=None) -> bool:
        zones, nodes = list(zones), list(nodes)
        blocked = self.blockers(robot, zones, nodes, lanes)
        if blocked:
            self._waiting[robot] = tuple(blocked)
            return False
        self._waiting.pop(robot, None)
        self._grant(robot, zones, nodes, lanes)
        return True

    def force(self, robot: str, zones=(), nodes=()) -> bool:
        zones, nodes = list(zones), list(nodes)
        for zone in zones:
            holders = self._holders[zone]
            if robot not in holders and len(holders) >= self._site.zones[zone].capacity:
                return False
        if any(self._nodes[node] not in ("", robot) for node in nodes):
            return False
        self._grant(robot, zones, nodes, None)
        return True

    def _grant(self, robot: str, zones, nodes, lanes) -> None:
        now = self._clock()
        held = self._held.setdefault(robot, [])
        for zone in zones:
            if robot not in self._holders[zone]:
                self._holders[zone][robot] = now
                held.append(zone)
                if lanes and zone in lanes:
                    self._direction[zone] = lanes[zone]
        mine = self._held_nodes.setdefault(robot, [])
        for node in nodes:
            later = self._nodes[node] and self._claims.get(node) == robot  # 앞 로봇이 놓을 때 받는다
            if self._nodes[node] != robot and not later:
                self._nodes[node] = robot
                mine.append(node)

    # ---- 앞 로봇이 쥔 노드를 놓는 대로 받기 ----
    def claim(self, robot: str, node: str) -> bool:
        return self._claims.setdefault(node, robot) == robot

    def unclaim(self, robot: str, node: str) -> None:
        if self._claims.get(node) == robot:
            del self._claims[node]

    def claimed_by(self, robot: str) -> tuple[str, ...]:
        return tuple(node for node, name in self._claims.items() if name == robot)

    # ---- 대기 기록 ----
    def stop_waiting(self, robot: str) -> None:
        self._waiting.pop(robot, None)

    def note_waiting(self, robot: str, items) -> None:
        if items:
            self._waiting[robot] = tuple(items)
        else:
            self._waiting.pop(robot, None)

    # ---- 구역과 노드 놓기 ----
    def release_zone(self, robot: str, zone: str) -> bool:
        if robot not in self._holders[zone]:
            return False
        del self._holders[zone][robot]
        self._held[robot].remove(zone)
        if not self._holders[zone]:
            self._direction.pop(zone, None)
        return True

    def release_node(self, robot: str, node: str) -> bool:
        if self._nodes[node] != robot:
            return False
        self._nodes[node] = ""
        self._held_nodes[robot].remove(node)
        heir = self._claims.pop(node, "")
        if heir:
            self._nodes[node] = heir
            self._held_nodes.setdefault(heir, []).append(node)
        return True

    # ---- 허락 기록 조회 ----
    def holders(self, zone: str) -> tuple[str, ...]:
        return tuple(self._holders[zone])

    def held_by(self, robot: str) -> tuple[str, ...]:
        return tuple(self._held.get(robot, ()))

    def node_holder(self, node: str) -> str:
        return self._nodes[node]

    def nodes_of(self, robot: str) -> tuple[str, ...]:
        return tuple(self._held_nodes.get(robot, ()))

    def lane_direction(self, zone: str) -> str:
        return self._direction.get(zone, "")

    def waiting(self) -> dict[str, tuple[str, ...]]:
        return dict(self._waiting)

    def acquired_at(self, zone: str) -> float | None:
        times = self._holders[zone].values()
        return min(times) if times else None

    def last_entry(self, zone: str) -> float | None:
        """가장 늦게 허락받은 로봇이 허락받은 시각(뒤따르는 간격은 여기서부터 잰다)."""
        return max(self._holders[zone].values(), default=None)
