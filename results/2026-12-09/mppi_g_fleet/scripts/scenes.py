"""운반 로봇만 MPPI G 칸 대 RPP 칸 Gazebo 판(2026-12-09)의 장면 · 칸 · 판 이름.

출처: a1207/g9b(681b6a04) results/2026-12-06/cleaner_yield_gz/scripts/scenes.py를 고쳤다.
- 장면 fleet8(v7, 운반 pode1 · pode2, 청소 pode3)과 d2(운반 pode1 · pode2 · pode3, 청소 없음).
- 칸 rpp(더하는 인자 없음)와 g(mppi_g_robots:=<운반 로봇> mppi_g_settle:=true).
- 관제 값은 main fleet_params.yaml 사본에서 장면의 PARAMS만 바꾼다(fleet8: clean_max_laps 1, d2: 없음).
run_g.sh(launch 인자 · 관제 파라미터 사본), end_watch.py(판 끝), g_metrics.py(지표), judge.py(판정)가 함께 읽는다.
판 이름은 <장면>_<칸>_<번호>(예: fleet8_g_3).
"""
from __future__ import annotations

from dataclasses import dataclass, field

END_AFTER_S = 3.0  # 끝 조건을 채운 뒤 이만큼 더 기록하고 끝낸다
NORMAL_ENDS = ("laps_end", "shipped", "limit")  # end_watch의 정상 끝 까닭


@dataclass(frozen=True)
class Scene:
    layout: str  # 배치(fleet_map_<layout>.yaml)
    scenario: str  # gz.launch scenario 인자
    transports: tuple  # 운반 로봇
    cleaner: str  # 청소 로봇(없으면 빈 값)
    shipped: int  # 판 끝에 필요한 ORDER_SHIPPED 수
    limit_s: float  # 판 상한(시뮬 초)
    launch_timeout: str  # launch 바깥 timeout(timeout 명령 꼴)
    launch_args: tuple
    params: dict = field(default_factory=dict)  # 관제 파라미터 사본에서 바꿀 값

    @property
    def robots(self) -> tuple:
        return (*self.transports, self.cleaner) if self.cleaner else self.transports


SCENES = {
    "fleet8": Scene("v7", "gz_v7", ("pode1", "pode2"), "pode3", 8, 900.0, "20m",
                    ("layout:=v7", "monitor:=false", "sim_dock_stub:=true", "cleaners:=pode3",
                     "cleaner_follow_wall:=true", "gui:=false", "rviz:=none", "fleet_record:=true"),
                    {"clean_max_laps": "1"}),
    "d2": Scene("d2", "gz_d2", ("pode1", "pode2", "pode3"), "", 8, 1800.0, "45m",
                ("layout:=d2", "monitor:=false", "sim_dock_stub:=true", "gui:=false", "rviz:=none",
                 "fleet_record:=true")),
}

CELLS = ("rpp", "g")


def parse_run(run_name: str) -> tuple[str, str, int]:
    """판 이름 <장면>_<칸>_<번호> -> (장면, 칸, 번호)."""
    parts = run_name.split("_")
    if len(parts) != 3 or parts[0] not in SCENES or parts[1] not in CELLS or not parts[2].isdigit():
        raise KeyError(run_name)
    return parts[0], parts[1], int(parts[2])


def launch_args(scene_name: str, cell: str) -> list[str]:
    """그 장면 · 칸의 ros2 launch 인자(argv 하나에 하나). g 칸의 로봇 목록은 빈칸이 든 한 인자다."""
    scene = SCENES[scene_name]
    if cell not in CELLS:
        raise KeyError(cell)
    out = [*scene.launch_args, f"scenario:={scene.scenario}"]
    if cell == "g":
        out += [f"mppi_g_robots:={' '.join(scene.transports)}", "mppi_g_settle:=true"]
    return out
