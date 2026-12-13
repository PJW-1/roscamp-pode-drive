#!/usr/bin/env python3
"""C 판(사용자 12-13 18:30)의 바뀐 조건 둘을 읽고 가르는 함수(ROS 없이 시험한다).
- 바퀴: robot_description의 바퀴 충돌 모양이 실물 폭(real)인가. 바퀴마다 원통 둘, 바퀴 포함 폭 0.112 ± 0.001 m.
- AMCL: 돌고 있는 AMCL 값이 실물 nav2_params.yaml의 AMCL 블록과 같은가. 12-13 15시 전 시뮬 값(LEGACY_SIM_AMCL)이
  바꾸던 키를 본다(launch_parts.LEGACY_SIM_AMCL과 같은 키, 여기 옮겨 적음: 이 파일은 설치본 없이도 돈다).
"""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET

AXIS_TOL = 1e-3  # 원통 축이 몸 y축과 이만큼 안에서 나란해야 폭 계산이 맞다

REAL_WIDTH_M = 0.112
WIDTH_TOL_M = 0.001
LEGACY_KEYS = ("z_hit", "z_rand", "max_beams", "laser_max_range", "update_min_d", "update_min_a")
# laser_max_range는 실물 100.0이고 옛 시뮬 12.0이었다. 지금 시뮬은 실물 블록 그대로라 100.0이어야 한다


def rpy_matrix(rpy) -> list:
    """URDF rpy(고정 축 x → y → z)를 회전 행렬로: R = Rz(yaw) · Ry(pitch) · Rx(roll)."""
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def matmul(a, b) -> list:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _rpy(origin) -> tuple:
    return tuple(float(v) for v in (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split())


def wheel_collisions(urdf: str) -> dict:
    """바퀴 링크마다 충돌 모양 목록(B2 wheel_probe.py와 같은 셈): 종류, 반지름, 길이, 몸 기준 |y| 안쪽 · 바깥쪽.
    원통은 축 방향(관절 rpy와 충돌 rpy를 합친 회전으로 본 몸 틀의 z축)의 y 성분 axis_y도 남긴다.
    관절 rpy는 링크 안 충돌 원점의 y를 옮기는 데에도 쓴다."""
    root = ET.fromstring(urdf)
    out = {}
    for name in ("l_wheel", "r_wheel"):
        joint_y, joint_r = 0.0, rpy_matrix((0.0, 0.0, 0.0))
        for joint in root.iter("joint"):
            child, origin = joint.find("child"), joint.find("origin")
            if child is not None and child.get("link") == name and origin is not None:
                joint_y = float(origin.get("xyz", "0 0 0").split()[1])
                joint_r = rpy_matrix(_rpy(origin))
        link = next((link for link in root.iter("link") if link.get("name") == name), None)
        shapes = []
        for c in (link.findall("collision") if link is not None else []):
            origin = c.find("origin")
            local = [float(v) for v in (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split()]
            y = joint_y + sum(joint_r[1][k] * local[k] for k in range(3))
            rot = matmul(joint_r, rpy_matrix(_rpy(origin)))
            g = c.find("geometry")
            cyl, ball = g.find("cylinder"), g.find("sphere")
            if cyl is not None:
                r, half = float(cyl.get("radius")), float(cyl.get("length")) / 2
                shapes.append({"type": "cylinder", "radius": r, "length": 2 * half, "axis_y": round(rot[1][2], 6),
                               "y_in": round(abs(y) - half, 6), "y_out": round(abs(y) + half, 6)})
            elif ball is not None:
                r = float(ball.get("radius"))
                shapes.append({"type": "sphere", "radius": r, "y_in": round(abs(y) - r, 6),
                               "y_out": round(abs(y) + r, 6)})
            else:
                shapes.append({"type": "other"})
        out[name] = shapes
    return out


def wheel_verdict(wheels: dict) -> tuple[bool, float | None, str]:
    """(실물 폭인가, 바퀴 포함 폭 m, 까닭)."""
    if set(wheels) != {"l_wheel", "r_wheel"} or any(not v for v in wheels.values()):
        return False, None, "wheel links or collisions missing"
    outer = [max(s.get("y_out", -1.0) for s in v) for v in wheels.values()]
    width = round(sum(outer), 6)
    kinds = [[s["type"] for s in v] for v in wheels.values()]
    if any(k != ["cylinder", "cylinder"] for k in kinds):
        return False, width, f"want two cylinders per wheel, got {kinds}"
    tilted = [s.get("axis_y") for v in wheels.values() for s in v if abs(abs(s.get("axis_y", 0.0)) - 1.0) > AXIS_TOL]
    if tilted:
        return False, width, f"cylinder axis is not along the wheel axle (axis_y {tilted})"
    if abs(width - REAL_WIDTH_M) > WIDTH_TOL_M:
        return False, width, f"width {width} is not {REAL_WIDTH_M} +- {WIDTH_TOL_M}"
    return True, width, "real"


def same(a, b) -> bool:
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
        return math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-9)
    return a == b


def amcl_verdict(running: dict, base: dict) -> tuple[bool, dict]:
    """(LEGACY_KEYS가 모두 실물 값인가, 실물 블록과 다른 키 전체 {키: [돌고 있는 값, 실물 값]})."""
    diff = {k: [running.get(k), v] for k, v in base.items() if not same(running.get(k), v)}
    ok = all(k in running and k in base and same(running[k], base[k]) for k in LEGACY_KEYS)
    return ok, diff


def params_of_dump(dump: dict, node: str = "/pode1/amcl") -> dict:
    """`ros2 param dump`의 YAML(dict)에서 그 노드의 ros__parameters를 평평하게(점으로 이은 키)."""
    block = dump.get(node, dump.get(node.lstrip("/"), {})).get("ros__parameters", {})
    flat = {}

    def walk(prefix, d):
        for k, v in d.items():
            key = f"{prefix}.{k}" if prefix else k
            if isinstance(v, dict):
                walk(key, v)
            else:
                flat[key] = v
    walk("", block)
    return flat


LAUNCH_PID = re.compile(r"All log files can be found below \S+-(\d+)\s*$")


def launch_pid(text: str) -> int | None:
    """ros2 launch 출력 첫 줄들의 로그 폴더 이름 끝 숫자 = launch 프로세스 pid(= 시뮬 Nav2 설정 파일 이름의 pid)."""
    for line in text.splitlines()[:20]:
        m = LAUNCH_PID.search(line)
        if m:
            return int(m.group(1))
    return None


def nav_params_verdict(params: dict, base_amcl: dict, want_plugin: str | None) -> dict:
    """launch가 실제로 넘긴 시뮬 Nav2 설정(dict)에서 AMCL · 계획기를 본다."""
    running = params.get("amcl", {}).get("ros__parameters", {})
    amcl_ok, diff = amcl_verdict(running, base_amcl)
    plugin = params.get("planner_server", {}).get("ros__parameters", {}).get("GridBased", {}).get("plugin")
    return {"amcl_ok": amcl_ok, "amcl_legacy_keys": {k: running.get(k) for k in LEGACY_KEYS},
            "amcl_diff_from_real": diff, "planner_plugin": plugin, "planner_ok": plugin == want_plugin}
