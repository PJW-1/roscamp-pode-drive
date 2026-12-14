"""ROS 없이 도는 계산 (비전 문서 4.1 · 4.2 · 4.3).

- `.npz` 캘리브레이션 → CameraInfo 칸 값
- 로봇 표 읽기와 검사 (포트 겹침, 로봇팔 포트, 없는 로봇)
- GStreamer 받기 파이프라인 문자열
- 기본 캘리브레이션 경로
"""

import os

import numpy as np

# 로봇팔 카메라 3대가 쓰는 포트(2026-12-09 배정). Pode는 이 포트를 받지 않는다(비전 문서 2.6).
ARM_CAMERA_PORTS = (5001, 5002, 5003)

DISTORTION_MODEL = "plumb_bob"


class TableError(ValueError):
    """로봇 표나 포트가 잘못됨."""


def camera_info_values(npz_path, width, height):
    """`.npz`의 `camera_matrix`(3×3) · `dist_coeffs`로 CameraInfo 칸 값을 만든다.

    p는 K에 0 열을 붙인 3×4, r은 단위 행렬이다.
    """
    with np.load(npz_path) as data:
        k = np.asarray(data["camera_matrix"], dtype=float)
        d = np.asarray(data["dist_coeffs"], dtype=float).ravel()
    if k.shape != (3, 3):
        raise ValueError(f"camera_matrix must be 3x3, got {k.shape} in {npz_path}")
    p = np.hstack([k, np.zeros((3, 1))])
    return {
        "width": int(width),
        "height": int(height),
        "distortion_model": DISTORTION_MODEL,
        "k": [float(v) for v in k.ravel()],
        "d": [float(v) for v in d],
        "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "p": [float(v) for v in p.ravel()],
    }


def check_port(port):
    """Pode 카메라 포트로 쓸 수 있는지 본다. 잘못되면 TableError."""
    if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
        raise TableError(f"udp_port must be an integer 1..65535, got {port!r}")
    if port in ARM_CAMERA_PORTS:
        raise TableError(
            f"udp_port {port} is an arm camera port {ARM_CAMERA_PORTS}; Pode must not use it"
        )
    return port


def check_robot_table(table):
    """로봇 표를 검사해 `{name: port}`를 돌려준다.

    표 모양: `{"robots": {name: {"udp_port": n, "calibration": f}}}`
    """
    robots = (table or {}).get("robots")
    if not isinstance(robots, dict) or not robots:
        raise TableError("robot table has no 'robots' entries")
    owner = {}
    for name, row in robots.items():
        if not isinstance(row, dict) or "udp_port" not in row:
            raise TableError(f"robot {name!r} has no udp_port")
        port = check_port(row["udp_port"])
        if port in owner:
            raise TableError(f"udp_port {port} is used by both {owner[port]!r} and {name!r}")
        owner[port] = name
    return {name: owner_port for owner_port, name in owner.items()}


def robot_port(table, robot):
    """표에서 로봇의 포트를 찾는다. 표가 잘못됐거나 로봇이 없으면 TableError."""
    ports = check_robot_table(table)
    if robot not in ports:
        raise TableError(f"robot {robot!r} is not in the robot table {sorted(ports)}")
    return ports[robot]


def load_robot_table(path):
    import yaml

    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def pipeline(udp_port, width, height):
    """비전 문서 4.2의 받기 파이프라인.

    `reuse=false`로 같은 포트를 두 프로그램이 받지 못하게 한다(2.6).
    """
    return (
        f"udpsrc port={int(udp_port)} reuse=false "
        'caps="application/x-rtp,media=video,encoding-name=H264,payload=96" ! '
        "rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! "
        f"video/x-raw,format=BGR,width={int(width)},height={int(height)} ! "
        "appsink max-buffers=1 drop=true sync=false"
    )


def default_calibration_path(share_dir, robot):
    return os.path.join(share_dir, "calib", f"{robot}.npz")


def calibration_path(calibration_file, share_dir, robot):
    """`calibration_file`이 비면 `share/pode_vision/calib/<robot>.npz`를 쓴다."""
    if calibration_file:
        return calibration_file
    return default_calibration_path(share_dir, robot)
