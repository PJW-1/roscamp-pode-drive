#!/usr/bin/env python3
"""관제 RViz용 지도를 PC에서 낸다(/fleet_view/map). 로봇이 꺼져 있어도 벽 · 진열대가 보인다."""
import sys
from pathlib import Path

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from PIL import Image
from rclpy.qos import DurabilityPolicy, QoSProfile

src = Path(sys.argv[1])
cfg = yaml.safe_load(src.read_text(encoding="utf-8"))
img = np.array(Image.open(src.parent / cfg["image"]).convert("L"))[::-1]
occ = (255 - img.astype(float)) / 255
grid = np.full(img.shape, -1, np.int8)
grid[occ > cfg["occupied_thresh"]] = 100
grid[occ < cfg["free_thresh"]] = 0
rclpy.init()
node = rclpy.create_node("fleet_map_pub")
msg = OccupancyGrid()
msg.header.frame_id = "map"
msg.info.resolution = float(cfg["resolution"])
msg.info.height, msg.info.width = img.shape
msg.info.origin.position.x, msg.info.origin.position.y = map(float, cfg["origin"][:2])
msg.info.origin.orientation.w = 1.0
msg.data = grid.flatten().tolist()
pub = node.create_publisher(OccupancyGrid, "/fleet_view/map",
                            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
pub.publish(msg)
rclpy.spin(node)
