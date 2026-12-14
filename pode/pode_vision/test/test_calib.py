"""비전 문서 4.7의 단위 시험 (ROS 없이 돈다)."""

import os

import numpy as np
import pytest
from pode_vision.calib import (
    TableError,
    calibration_path,
    camera_info_values,
    check_robot_table,
    pipeline,
    robot_port,
)

TABLE = {
    "robots": {
        "pode1": {"udp_port": 4000, "calibration": "pode1.npz"},
        "pode2": {"udp_port": 4001, "calibration": "pode2.npz"},
        "pode3": {"udp_port": 4002, "calibration": "pode3.npz"},
    }
}


def test_camera_info_from_npz(tmp_path):
    k = np.array([[560.0, 0.0, 312.0], [0.0, 561.0, 255.0], [0.0, 0.0, 1.0]])
    d = np.array([[0.1, -0.2, 0.001, 0.002, 0.3]])
    path = tmp_path / "cam.npz"
    np.savez(path, camera_matrix=k, dist_coeffs=d)

    info = camera_info_values(path, 640, 480)

    assert info["width"] == 640 and info["height"] == 480
    assert info["distortion_model"] == "plumb_bob"
    assert info["k"] == pytest.approx(k.ravel().tolist())
    assert len(info["k"]) == 9
    assert info["d"] == pytest.approx(d.ravel().tolist())
    assert len(info["d"]) == 5
    assert len(info["p"]) == 12
    assert np.allclose(np.reshape(info["p"], (3, 4)), np.hstack([k, np.zeros((3, 1))]))


def test_robot_table_duplicate_port():
    table = {"robots": {"pode1": {"udp_port": 4000}, "pode2": {"udp_port": 4000}}}
    with pytest.raises(TableError, match="4000"):
        check_robot_table(table)
    assert check_robot_table(TABLE) == {"pode1": 4000, "pode2": 4001, "pode3": 4002}


def test_robot_table_unknown_robot():
    with pytest.raises(TableError, match="pode9"):
        robot_port(TABLE, "pode9")
    assert robot_port(TABLE, "pode2") == 4001


def test_robot_table_reserved_port():
    for arm_port in (5001, 5002, 5003):
        table = {"robots": {"pode1": {"udp_port": 4000}, "pode2": {"udp_port": arm_port}}}
        with pytest.raises(TableError, match="arm camera"):
            check_robot_table(table)


def test_pipeline_has_port():
    text = pipeline(4001, 640, 480)
    assert "udpsrc port=4001 reuse=false " in text
    assert "appsink max-buffers=1 drop=true" in text
    assert "video/x-raw,format=BGR,width=640,height=480" in text
    assert "encoding-name=H264,payload=96" in text


def test_default_calibration_path():
    share = os.path.join("opt", "share", "pode_vision")
    assert calibration_path("", share, "pode2") == os.path.join(share, "calib", "pode2.npz")
    assert calibration_path("/x/my.npz", share, "pode2") == "/x/my.npz"
