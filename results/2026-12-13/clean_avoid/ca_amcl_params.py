#!/usr/bin/env python3
"""판 중 /pode3/amcl 파라미터를 읽어 판 폴더에 기록한다(사용자 12-13 15:25: 시뮬 AMCL을 실물 값으로 바꾼 뒤 판마다 확인).

사용: ca_amcl_params.py --out <판 폴더> [--node /pode3/amcl] [--wait-s 300]
      ca_amcl_params.py --status <판 폴더>/amcl_params.json   (match · differ · unread를 찍는다, 실행기가 판 끝에 쓴다)
쓰는 것: <판 폴더>/amcl_params.json
  {"node", "read": {키: 값} 또는 null, "expected": {키: 값}, "expected_from", "match": 참 · 거짓 · null, "differ", "why"}
  expected는 설치본 pode_nav_config params/nav2_params.yaml의 amcl 값(실물 설정)이다.
  match는 MUST 키(z_hit · z_rand)가 실물 값과 같은가다(그리고 기준 YAML의 그 값이 README 1.1에 적은 NAMED와 같은가).
  MUST 키를 못 읽었거나 비어(NOT_SET → None) 있으면 null(못 읽음)이다. 나머지 키는 기록만 한다.
끝 코드: 0 같음, 3 다름, 4 못 읽음(wait-s 안에 서비스가 뜨지 않음 · 응답 없음).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

KEYS = ("z_hit", "z_rand", "max_beams", "laser_max_range", "update_min_d", "update_min_a")
READ_KEYS = (*KEYS, "alpha1", "alpha2", "alpha3", "alpha4")  # alpha는 기록만, D29 판은 row.py가 0.05인지 본다
MUST = ("z_hit", "z_rand")
NAMED = {"z_hit": 0.5, "z_rand": 0.5}  # README 1.1이 적은 실물 값(기준 YAML이 옛 값이면 거짓 일치가 되지 않게)


def expected_from(nav2_params: Path) -> dict:
    """실물 Nav2 설정 파일에서 amcl의 KEYS 값을 읽는다."""
    import yaml
    amcl = yaml.safe_load(nav2_params.read_text(encoding="utf-8"))["amcl"]["ros__parameters"]
    return {k: amcl.get(k) for k in KEYS}


def same(a, b) -> bool:
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool) and not isinstance(b, bool):
        return math.isclose(float(a), float(b), rel_tol=0.0, abs_tol=1e-9)
    return a == b


def compare(read: dict | None, expected: dict) -> tuple:
    """-> (match, differ): match는 MUST 키가 모두 같고 기준이 NAMED와 같은가(MUST를 못 읽었거나 비었으면 None),
    differ는 읽은 값과 기준이 다른 키 전부 {키: [읽은 값, 실물 값]}. 기준이 NAMED와 다르면 {키: [기준, NAMED]}를 더한다."""
    if read is None or any(read.get(k) is None for k in MUST):
        return None, {}
    differ = {k: [read.get(k), expected.get(k)] for k in KEYS if not same(read.get(k), expected.get(k))}
    for k, v in NAMED.items():
        if not same(expected.get(k), v):
            differ.setdefault(k, [expected.get(k), v])
    return all(k not in differ for k in MUST), differ


def status(path: Path) -> str:
    """판 폴더의 amcl_params.json -> match · differ · unread(없거나 깨졌거나 match가 null)."""
    try:
        d = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return "unread"
    return {True: "match", False: "differ"}.get(d.get("match") if isinstance(d, dict) else None, "unread")


def read_params(node_name: str, wait_s: float):
    """-> ({키: 값}, why). 못 읽으면 (None, 까닭)."""
    import rclpy
    from rcl_interfaces.srv import GetParameters
    from rclpy.parameter import parameter_value_to_python
    rclpy.init()
    node = rclpy.create_node(f"ca_amcl_params_{os.getpid()}")
    try:
        cli = node.create_client(GetParameters, f"{node_name}/get_parameters")
        deadline = time.monotonic() + wait_s
        while not cli.wait_for_service(timeout_sec=2.0):
            if time.monotonic() > deadline:
                return None, f"{node_name}/get_parameters not up in {wait_s:.0f} s"
        fut = cli.call_async(GetParameters.Request(names=list(READ_KEYS)))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
        res = fut.result()
        if res is None:
            return None, "no reply in 15 s"
        return {k: parameter_value_to_python(v) for k, v in zip(READ_KEYS, res.values)}, ""
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path)
    ap.add_argument("--status", type=Path, help="amcl_params.json의 상태만 찍는다(끝 코드도 0 · 3 · 4)")
    ap.add_argument("--node", default="/pode3/amcl")
    ap.add_argument("--wait-s", type=float, default=300.0)
    a = ap.parse_args(argv)
    if a.status:
        st = status(a.status)
        print(st)
        return {"match": 0, "differ": 3}.get(st, 4)
    if a.out is None:
        ap.error("--out or --status")
    from ament_index_python.packages import get_package_share_directory
    src = Path(get_package_share_directory("pode_nav_config")) / "params" / "nav2_params.yaml"
    expected = expected_from(src)
    t0 = time.time()
    read, why = read_params(a.node, a.wait_s)
    match, differ = compare(read, expected)
    if match is None and read is not None:
        why = "z_hit or z_rand not set on the node"
    rec = {"node": a.node, "read": read, "expected": expected, "expected_from": str(src), "match": match,
           "differ": differ, "why": why, "read_after_s": round(time.time() - t0, 1)}
    (a.out / "amcl_params.json").write_text(json.dumps(rec, ensure_ascii=False) + "\n", encoding="utf-8")
    print(json.dumps(rec, ensure_ascii=False))
    return 4 if match is None else 0 if match else 3


if __name__ == "__main__":
    sys.exit(main())
