"""카메라 받는 노드 camera_rx (비전 문서 4.2).

로봇 한 대의 RTP/H.264 UDP 영상을 받아 풀고, 같은 stamp로
`camera/image_raw`(bgr8)와 `camera/camera_info`를 낸다.

    ros2 run pode_vision camera_rx --ros-args -r __ns:=/pode1 -p robot:=pode1 -p udp_port:=4000

- 영상 받기(파이프라인 열기 포함)는 별도 스레드에서 한다. 영상이 오지 않으면
  `cv2.VideoCapture` 열기가 돌아오지 않기 때문이다(처리기록 3 · 5절).
- 영상이 `stale_warn_s` 동안 없으면 1 s 간격으로 경고하고 계속 기다린다.
- 파이프라인을 못 열면(같은 포트를 다른 프로그램이 받는 중 등) error 로그 후 종료 코드 1.
- 영상은 돌리지 않는다. 화면 창을 띄우지 않는다.
"""

import os
import sys
import threading
import time

import cv2
import rclpy
from ament_index_python.packages import get_package_share_directory
from pode_vision.calib import TableError, calibration_path, camera_info_values, check_port, pipeline
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

PACKAGE = "pode_vision"
WARN_PERIOD_S = 1.0
CHECK_PERIOD_S = 0.2
READ_RETRY_S = 1.0


class StartError(RuntimeError):
    """노드를 시작할 수 없음(파라미터 · 캘리브레이션)."""


class CameraRx(Node):
    def __init__(self):
        super().__init__("camera_rx")
        self.robot = self.declare_parameter("robot", "").value
        self.udp_port = self.declare_parameter("udp_port", 0).value
        self.width = self.declare_parameter("width", 640).value
        self.height = self.declare_parameter("height", 480).value
        calibration_file = self.declare_parameter("calibration_file", "").value
        self.frame_id = self.declare_parameter("frame_id", "camera_optical_frame").value
        self.stale_warn_s = float(self.declare_parameter("stale_warn_s", 1.0).value)

        if not self.robot:
            raise StartError("parameter 'robot' is required (pode1 | pode2 | pode3)")
        if not self.udp_port:
            raise StartError("parameter 'udp_port' is required (Pode: 4000 | 4001 | 4002)")
        try:
            check_port(self.udp_port)
        except TableError as exc:
            raise StartError(str(exc)) from exc

        share = get_package_share_directory(PACKAGE)
        calib = calibration_path(calibration_file, share, self.robot)
        if not os.path.isfile(calib):
            raise StartError(f"calibration file not found: {calib}")
        try:
            values = camera_info_values(calib, self.width, self.height)
        except (KeyError, ValueError, OSError) as exc:
            raise StartError(f"cannot read calibration {calib}: {exc}") from exc
        self.info_template = values

        self.pub_image = self.create_publisher(Image, "camera/image_raw", qos_profile_sensor_data)
        self.pub_info = self.create_publisher(
            CameraInfo, "camera/camera_info", qos_profile_sensor_data
        )

        self.pipeline = pipeline(self.udp_port, self.width, self.height)
        self.fatal = None  # 스레드가 남기는 치명 오류 문장
        self.frames = 0
        self.started = time.monotonic()
        self.last_frame = None  # 마지막 영상을 받은 monotonic 시각
        self.last_warn = 0.0
        self.lock = threading.Lock()
        self.done = threading.Event()

        self.worker = threading.Thread(target=self._receive, name="camera_rx_worker", daemon=True)
        self.worker.start()
        self.create_timer(CHECK_PERIOD_S, self._check)
        self.get_logger().info(
            f"robot={self.robot} udp_port={self.udp_port} {self.width}x{self.height} "
            f"calibration={calib} frame_id={self.frame_id}"
        )
        self.get_logger().info(f"pipeline: {self.pipeline}")

    # ---------------------------------------------------------------- 받기 스레드
    def _receive(self):
        cap = cv2.VideoCapture(self.pipeline, cv2.CAP_GSTREAMER)
        if not cap.isOpened():
            self.fatal = (
                f"cannot open the receive pipeline on udp port {self.udp_port} "
                "(another program may be receiving this port; check `ss -ulpn`)"
            )
            return
        self.get_logger().info(f"receiving on udp port {self.udp_port}")
        while not self.done.is_set():
            ok, frame = cap.read()
            if not ok or frame is None:
                if self.done.is_set():
                    break
                self.get_logger().warning(
                    f"read failed on udp port {self.udp_port}; reopening in {READ_RETRY_S:.0f} s"
                )
                cap.release()
                time.sleep(READ_RETRY_S)
                cap = cv2.VideoCapture(self.pipeline, cv2.CAP_GSTREAMER)
                if not cap.isOpened():
                    self.fatal = f"cannot reopen the receive pipeline on udp port {self.udp_port}"
                    return
                continue
            self._publish(frame)
        cap.release()

    def _publish(self, frame):
        h, w = frame.shape[:2]
        stamp = self.get_clock().now().to_msg()

        img = Image()
        img.header.stamp = stamp
        img.header.frame_id = self.frame_id
        img.height = h
        img.width = w
        img.encoding = "bgr8"
        img.is_bigendian = 0
        img.step = w * 3
        img.data = frame.tobytes()

        v = self.info_template
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frame_id
        info.width = v["width"]
        info.height = v["height"]
        info.distortion_model = v["distortion_model"]
        info.k = v["k"]
        info.d = v["d"]
        info.r = v["r"]
        info.p = v["p"]

        self.pub_image.publish(img)
        self.pub_info.publish(info)
        with self.lock:
            self.frames += 1
            self.last_frame = time.monotonic()

    # ---------------------------------------------------------------- 감시 타이머
    def _check(self):
        if self.fatal:
            return
        now = time.monotonic()
        with self.lock:
            since = self.last_frame if self.last_frame is not None else self.started
            frames = self.frames
        idle = now - since
        if idle >= self.stale_warn_s and now - self.last_warn >= WARN_PERIOD_S:
            self.last_warn = now
            what = "no image yet" if frames == 0 else "no image"
            self.get_logger().warning(
                f"{what} for {idle:.1f} s on udp port {self.udp_port} (frames so far: {frames})"
            )

    def stop(self):
        self.done.set()


def main(args=None):
    rclpy.init(args=args)
    code = 0
    node = None
    try:
        node = CameraRx()
        while rclpy.ok() and node.fatal is None:
            rclpy.spin_once(node, timeout_sec=CHECK_PERIOD_S)
        if node.fatal:
            node.get_logger().error(node.fatal)
            code = 1
    except StartError as exc:
        rclpy.logging.get_logger("camera_rx").error(str(exc))
        code = 1
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
