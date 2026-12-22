"""Isaac Sim(Windows)의 핑키 한 대를 WSL ROS 2에 잇는다 (6단계 두 번째 일).

/cmd_vel을 받아 바퀴를 돌리고 /clock, odom, tf, tf_static, joint_states, scan, sim/truth(참 자세)를 낸다.
이름 · 틀 · 주기는 Gazebo 경로(sim/fleet_gz_sim)와 맞춘다. 화면은 기본으로 없고 --gui면 창을 띄운다.

    python robot_bridge.py --peer <WSL eth0 IP> --out <폴더> [--start 0.40,0.49,0] [--arena <usd> 또는 v7] [--ns pode1] [--gui]

--seconds가 지나거나 <out>/stop 파일이 생기면 끝난다. 결과: <out>/truth.csv(참 자세 · 오도메트리 · 명령), <out>/bridge.json.
라이다는 PhysX 레이캐스트(1도마다 한 줄)다: 카메라 렌더링이 필요 없어 10 GB GPU에서도 가볍고, 충돌 모양과 바로 비교된다.
"""

import argparse
import csv
import json
import math
import os
import time
from pathlib import Path

import arena_map
import bridge_math as bm
import fault
from ros_link import ros_env

PINKY_USD = os.environ.get("PINKY_USD", r"C:\isaac_assets\pinky\usd\nomerge\pinky\pinky.usda")
ROBOT = "/World/Robot"
BODY = ROBOT + "/Geometry/base_footprint/base_link"
PHYSICS_DT = 1 / 200
STEPS = 2  # 물리 두 걸음(10 ms)마다 ROS를 한 번 돌리고 /clock을 낸다
TICK = PHYSICS_DT * STEPS
ODOM_EVERY, SCAN_EVERY, DRAW_EVERY = 3, 10, 3  # 틱: odom · tf · joint_states · truth 33 Hz, scan 10 Hz, 화면 33 Hz
WHEEL_EFFORT = 0.5  # N·m, learning/sim_check/pinky_cfg.py와 같음
FLOOR_FRICTION = WHEEL_FRICTION = 1.0
CASTER_FRICTION = 0.1  # Gazebo 모델과 같음
VIDEO_EVERY, VIDEO_SIZE = 10, (1280, 720)  # 틱: 10 fps
VIDEO_NOTE = "로봇이 스스로 막힌 것이 아니라, 주행 중에 막힌 자리({})로 옮겨 놓은 장면이다(fault.py). 화면에서 로봇이 순간 옮겨진다.\n"
VIDEO_FROM, VIDEO_AT = (0.99, -0.75, 1.60), (0.99, 0.45, 0.0)  # 경기장 남쪽 위에서 가운데를 내려다본다


def pose(text: str) -> tuple[float, float, float]:
    x, y, yaw = (float(v) for v in text.split(","))
    return x, y, yaw


def args():
    p = argparse.ArgumentParser()
    p.add_argument("--peer", required=True, help="WSL eth0 IP (ip -4 addr show eth0)")
    p.add_argument("--domain", type=int, default=88)
    p.add_argument("--ns", default="", help="로봇 이름(예: pode1). 주면 주제가 /pode1/... 이 된다. /clock은 그대로")
    p.add_argument("--start", type=pose, default=(0.40, 0.49, 0.0), help="x,y,yaw (m, rad)")
    p.add_argument("--arena", help="쓸 경기장 USD, 또는 배치 이름(v7): 구역 지도의 벽과 진열대를 상자로 놓는다. 없으면 임시 경기장")
    p.add_argument("--box", type=arena_map.box, action="append", default=[],
                   help="막는 상자 x,y,크기 x,크기 y (m, 가운데 기준). 여러 번 줄 수 있다. 관제와 Nav2에는 알리지 않는다")
    p.add_argument("--fault", choices=fault.CASES, help="Nav2 다리를 달리기 시작하면 로봇을 막힌 자리로 옮기고 틀린 자리를 AMCL에 알린다(fault.py)")
    p.add_argument("--video", action="store_true", help="비스듬히 위에서 본 영상을 <out>/video.mp4로 남긴다")
    p.add_argument("--seconds", type=float, default=300.0, help="돌 시간(실제 s)")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--gui", action="store_true")
    return p.parse_args()


class RosSide:
    """ROS 쪽: 받은 /cmd_vel을 cmd에 두고, 시뮬 시각 t(s)로 도장을 찍어 내보낸다."""

    def __init__(self, ns: str):
        import rclpy
        from builtin_interfaces.msg import Time
        from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState, LaserScan
        from tf2_msgs.msg import TFMessage

        self.rclpy, self.Time, self.TransformStamped = rclpy, Time, TransformStamped
        self.Odometry, self.Clock, self.TFMessage = Odometry, Clock, TFMessage
        self.JointState, self.LaserScan = JointState, LaserScan
        self.PoseWithCovarianceStamped = PoseWithCovarianceStamped
        rclpy.init()
        self.node = node = rclpy.create_node("isaac_robot_bridge", namespace=ns)
        self.cmd, self.cmd_count = (0.0, 0.0), 0
        node.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.clock = node.create_publisher(Clock, "/clock", 10)
        self.odom = node.create_publisher(Odometry, "odom", 10)
        self.truth = node.create_publisher(Odometry, "sim/truth", 10)
        self.joints = node.create_publisher(JointState, "joint_states", 10)
        self.scan = node.create_publisher(LaserScan, "scan", 10)
        self.tf = node.create_publisher(TFMessage, "tf", 10)
        self.place = node.create_publisher(PoseWithCovarianceStamped, "initialpose", 10)  # --fault일 때만 낸다
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_static = node.create_publisher(TFMessage, "tf_static", latched)
        self.tf_static.publish(TFMessage(transforms=[self.transform(0.0, *tf) for tf in bm.STATIC_TF]))

    def on_cmd(self, msg):
        self.cmd, self.cmd_count = (msg.linear.x, msg.angular.z), self.cmd_count + 1

    def stamp(self, t: float):
        ns = round(t * 1e9)
        return self.Time(sec=ns // 10**9, nanosec=ns % 10**9)

    def transform(self, t, parent, child, xyz, yaw):
        m = self.TransformStamped()
        m.header.stamp, m.header.frame_id, m.child_frame_id = self.stamp(t), parent, child
        m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = map(float, xyz)
        m.transform.rotation.z, m.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return m

    def odometry(self, t, frame, pose, v, w):
        m = self.Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = self.stamp(t), frame, "base_footprint"
        m.pose.pose.position.x, m.pose.pose.position.y = pose[0], pose[1]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
        return m

    def publish_state(self, t, odom, odom_vel, truth, truth_vel, joints) -> None:
        self.odom.publish(self.odometry(t, "odom", odom, *odom_vel))
        self.tf.publish(self.TFMessage(transforms=[
            self.transform(t, "odom", "base_footprint", (odom[0], odom[1], 0.0), odom[2])]))
        self.truth.publish(self.odometry(t, "map", truth, *truth_vel))
        m = self.JointState(name=list(joints), position=[p for p, _ in joints.values()],
                            velocity=[v for _, v in joints.values()])
        m.header.stamp = self.stamp(t)
        self.joints.publish(m)

    def tell_place(self, t, pose) -> None:
        """사람이 자리를 잡아 줄 때처럼 initialpose를 낸다. 퍼짐은 agent_gz/inject.py와 같다."""
        m = self.PoseWithCovarianceStamped()
        m.header.stamp, m.header.frame_id = self.stamp(t), "map"
        m.pose.pose.position.x, m.pose.pose.position.y = pose[0], pose[1]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.0004
        m.pose.covariance[35] = 0.0025
        self.place.publish(m)

    def publish_scan(self, t, ranges) -> None:
        m = self.LaserScan(angle_min=-math.pi, angle_max=math.pi - 2 * math.pi / bm.RAYS,
                           angle_increment=2 * math.pi / bm.RAYS, scan_time=SCAN_EVERY * TICK,
                           range_min=bm.RANGE_MIN, range_max=bm.RANGE_MAX, ranges=ranges)
        m.header.stamp, m.header.frame_id = self.stamp(t), "rplidar_link"
        self.scan.publish(m)

    def tick(self, t: float) -> None:
        self.clock.publish(self.Clock(clock=self.stamp(t)))
        self.rclpy.spin_once(self.node, timeout_sec=0)


def build_stage(a) -> None:
    """바닥 · 경기장 · 로봇을 메모리 안의 새 무대에 놓는다. 로봇 USD는 참조만 하고 고치지 않는다."""
    import omni.usd
    from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics, UsdShade

    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    UsdLux.DomeLight.Define(stage, "/World/Light").CreateIntensityAttr(1000.0)

    def friction(name, value, combine):
        material = UsdShade.Material.Define(stage, f"/World/Materials/{name}")
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr(value)
        api.CreateDynamicFrictionAttr(value)
        PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(combine)
        return material

    def bind(prim, material):
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, "physics")

    floor = friction("floor", FLOOR_FRICTION, "average")

    def box(name, x, y, sx, sy, z0, z1, color):
        cube = UsdGeom.Cube.Define(stage, f"/World/Arena/{name}")
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(x, y, (z0 + z1) / 2))
        cube.AddScaleOp().Set(Gf.Vec3f(sx, sy, z1 - z0))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        bind(cube.GetPrim(), floor)

    if a.arena in arena_map.LAYOUTS:
        boxes = arena_map.boxes(a.arena)
        x0, y0, x1, y1 = (f(b[i] for b in boxes.values()) for i, f in enumerate((min, min, max, max)))
        box("floor", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, -0.05, 0.0, (0.3, 0.3, 0.3))
        for name, (x0, y0, x1, y1, h) in boxes.items():
            box(name, (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.0, h, (0.7, 0.7, 0.7))
    elif a.arena:
        if not stage.DefinePrim("/World/Arena", "Xform").GetReferences().AddReference(a.arena):
            raise SystemExit(f"cannot reference {a.arena}")
    else:
        lx, ly, t = bm.ARENA_X, bm.ARENA_Y, bm.WALL_T
        gray, wood = (0.7, 0.7, 0.7), (0.6, 0.4, 0.2)
        box("floor", lx / 2, ly / 2, lx + 2 * t, ly + 2 * t, -0.05, 0.0, (0.3, 0.3, 0.3))
        box("west", -t / 2, ly / 2, t, ly + 2 * t, 0.0, bm.WALL_H, gray)
        box("east", lx + t / 2, ly / 2, t, ly + 2 * t, 0.0, bm.WALL_H, gray)
        box("south", lx / 2, -t / 2, lx, t, 0.0, bm.WALL_H, gray)
        box("north", lx / 2, ly + t / 2, lx, t, 0.0, bm.WALL_H, gray)
        for i, (x, y, sx, sy, h) in enumerate(bm.BOXES):
            box(f"box{i}", x, y, sx, sy, 0.0, h, wood)

    for i, (x0, y0, x1, y1, h) in enumerate(a.box):
        box(f"blocking_box{i}", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.0, h, (0.8, 0.3, 0.1))

    robot = stage.DefinePrim(ROBOT, "Xform")
    robot.GetReferences().AddReference(PINKY_USD)
    place = UsdGeom.XformCommonAPI(robot)
    place.SetTranslate(Gf.Vec3d(a.start[0], a.start[1], 0.002))
    place.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(a.start[2])))
    PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(BODY)).CreateEnabledSelfCollisionsAttr(False)
    for joint in bm.WHEEL_JOINTS:  # USD의 속도 모드(kp 0, kd 1 N·m·s/rad)를 그대로 쓰고 힘만 막는다
        UsdPhysics.DriveAPI(stage.GetPrimAtPath(f"{ROBOT}/Physics/{joint}"), "angular").CreateMaxForceAttr(WHEEL_EFFORT)
    for joint in ("caster_rotate_joint", "caster_wheel_joint"):  # 캐스터는 힘 없이 따라 돈다
        UsdPhysics.DriveAPI(stage.GetPrimAtPath(f"{ROBOT}/Physics/{joint}"), "angular").CreateDampingAttr(0.0)
    wheel, caster = friction("wheel", WHEEL_FRICTION, "average"), friction("caster", CASTER_FRICTION, "min")
    for name, side in (("l_wheel", 1), ("r_wheel", -1)):  # 제조사의 공(폭 0.153 m)을 끄고 실물 폭의 원통을 단다
        UsdPhysics.CollisionAPI(stage.GetPrimAtPath(f"{BODY}/{name}/sphere")).CreateCollisionEnabledAttr(False)
        for part, (radius, length, y) in bm.wheel_cylinders().items():
            cylinder = UsdGeom.Cylinder.Define(stage, f"{BODY}/{name}/{part}")
            cylinder.CreateAxisAttr(UsdGeom.Tokens.y)
            cylinder.CreateRadiusAttr(radius)
            cylinder.CreateHeightAttr(length)
            cylinder.CreatePurposeAttr(UsdGeom.Tokens.guide)
            cylinder.AddTranslateOp().Set(Gf.Vec3d(0.0, side * y, 0.0))
            UsdPhysics.CollisionAPI.Apply(cylinder.GetPrim())
            bind(cylinder.GetPrim(), wheel)
    bind(stage.GetPrimAtPath(f"{BODY}/caster_mount_link/caster_roate_link/caster_wheel/sphere"), caster)


def cast_scan(query, position, q) -> tuple[list[float], int]:
    """라이다 중심에서 레이 360개. 자기 몸(라이다 통)을 맞지 않게 RANGE_MIN 밖에서 쏜다. (거리들, 자기 몸에 맞은 수)."""
    import carb

    center = [p + d for p, d in zip(position, bm.rotate(q, bm.LIDAR_IN_BASE), strict=True)]
    ranges, own = [], 0
    for a in bm.ray_angles():
        d = bm.rotate(q, (-math.cos(a), -math.sin(a), 0.0))  # rplidar_link는 base_link에서 180도 돌아 있다
        start = [c + bm.RANGE_MIN * v for c, v in zip(center, d, strict=True)]
        hit = query.raycast_closest(carb.Float3(*start), carb.Float3(*d), bm.RANGE_MAX - bm.RANGE_MIN)
        own += bool(hit["hit"]) and hit["collision"].startswith(ROBOT)
        ranges.append(bm.RANGE_MIN + hit["distance"] if hit["hit"] else math.inf)
    return ranges, own


class Video:
    """그림을 <out>/frames에 PNG로 쌓고 끝에 mp4로 묶는다(.venv의 OpenCV는 mp4를 못 써서 omni.videoencoding을 쓴다)."""

    def __init__(self, out: Path):
        import omni.replicator.core as rep
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("omni.videoencoding")
        camera = rep.create.camera(position=VIDEO_FROM, look_at=VIDEO_AT)
        self.rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self.rgb.attach(rep.create.render_product(camera, VIDEO_SIZE))
        self.out, self.count = out, 0
        (out / "frames").mkdir()

    def shoot(self) -> None:
        import cv2

        picture = self.rgb.get_data()
        if picture.size:  # 첫 그림은 아직 비어 있을 수 있다
            cv2.imwrite(str(self.out / f"frames/{self.count:05d}.png"), cv2.cvtColor(picture, cv2.COLOR_RGBA2BGRA),
                        [cv2.IMWRITE_PNG_COMPRESSION, 1])
            self.count += 1

    def close(self) -> bool:
        from video_encoding import encode_image_file_sequence

        fps = round(1 / (VIDEO_EVERY * TICK))
        return bool(self.count and encode_image_file_sequence(str(self.out / "frames/%05d.png"), 0, fps, str(self.out / "video.mp4"), True))


def run(a, app) -> tuple[dict, Video | None]:
    from isaacsim.core.experimental.prims import Articulation
    from isaacsim.core.simulation_manager import SimulationManager
    from omni.physx import get_physx_scene_query_interface

    build_stage(a)
    app.update()
    if SimulationManager.get_active_physics_engine() != "physx":
        SimulationManager.switch_physics_engine("physx")
    SimulationManager.setup_simulation(dt=PHYSICS_DT, device="cpu")
    robot = Articulation(BODY)
    SimulationManager.initialize_physics()
    names = list(robot.dof_names)
    wheels = [names.index(j) for j in bm.WHEEL_JOINTS]
    query, ros = get_physx_scene_query_interface(), RosSide(a.ns)

    video = Video(a.out) if a.video else None

    def joint_state():
        return robot.get_dof_positions().numpy()[0].tolist(), robot.get_dof_velocities().numpy()[0].tolist()

    angles, _ = joint_state()
    odom = bm.WheelOdom(angles[wheels[0]], angles[wheels[1]])
    v = w = scan_ms = forward = t = 0.0
    position = (*a.start[:2], 0.0)
    trouble, truth, held = fault.Fault(a.fault, a.start) if a.fault else None, a.start, False
    n = late = own_hits = 0
    log = (a.out / "truth.csv").open("w", newline="")
    rows = csv.writer(log)
    rows.writerow("t x y yaw odom_x odom_y odom_yaw cmd_v cmd_w".split())
    print(f"[robot_bridge] running, domain {a.domain}, peer {a.peer}, ns {a.ns!r} at {time.strftime('%H:%M:%S')}", flush=True)
    begin = due = time.perf_counter()
    while time.perf_counter() - begin < a.seconds and not (n % 100 == 0 and (a.out / "stop").exists()):
        if trouble:
            held, move, tell = trouble.step(t, truth, forward)
            if move:  # 바퀴 각도는 그대로라 오도메트리는 이 이동을 모른다
                robot.set_world_poses([[*move[:2], position[2]]], [[math.cos(move[2] / 2), 0.0, 0.0, math.sin(move[2] / 2)]])
                robot.set_velocities([[0.0] * 3], [[0.0] * 3])
                robot.set_dof_velocities([[0.0] * len(names)])
            if tell:
                ros.tell_place(t, tell)
        go = (0.0, 0.0) if held else ros.cmd
        v = bm.limit_rate(v, go[0], bm.MAX_ACCEL * TICK)
        w = bm.limit_rate(w, go[1], bm.MAX_ACCEL * TICK)
        robot.set_dof_velocity_targets([bm.twist_to_wheels(v, w)], dof_indices=wheels)
        SimulationManager.step(steps=STEPS)
        n += 1
        t = n * TICK
        ros.tick(t)
        if n % ODOM_EVERY == 0 or n % SCAN_EVERY == 0:
            position, q = (x.numpy()[0].tolist() for x in robot.get_world_poses())
        if n % ODOM_EVERY == 0:
            angles, speeds = joint_state()
            odom.update(angles[wheels[0]], angles[wheels[1]])
            left, right = (speeds[i] * bm.WHEEL_RADIUS for i in wheels)
            truth = (position[0], position[1], bm.yaw_of(*q))
            linear, angular = (x.numpy()[0].tolist() for x in robot.get_velocities())
            forward = linear[0] * math.cos(truth[2]) + linear[1] * math.sin(truth[2])
            here = (odom.x, odom.y, odom.yaw)
            ros.publish_state(t, here, ((left + right) / 2, (right - left) / bm.WHEEL_SEPARATION), truth,
                              (forward, angular[2]), dict(zip(names, zip(angles, speeds, strict=True), strict=True)))
            rows.writerow([round(x, 6) for x in (t, *truth, *here, *ros.cmd)])
        if n % SCAN_EVERY == 0:
            t0 = time.perf_counter()
            ranges, own = cast_scan(query, position, q)
            scan_ms, own_hits = max(scan_ms, (time.perf_counter() - t0) * 1000), own_hits + own
            ros.publish_scan(t, ranges)
        if (a.gui and n % DRAW_EVERY == 0) or (video and n % VIDEO_EVERY == 0):
            app.update()
        if video and n % VIDEO_EVERY == 0:
            video.shoot()
        due += TICK
        wait = due - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        elif wait < -0.1:  # 많이 밀리면 몰아서 따라잡지 않고 시뮬 시각이 느려지게 둔다
            due, late = time.perf_counter(), late + 1
    wall = time.perf_counter() - begin
    log.close()
    ros.node.destroy_node()
    ros.rclpy.shutdown()
    return dict(start=a.start, arena=a.arena or "temporary", ns=a.ns, domain=a.domain,
                boxes={f"box{i}": b for i, b in enumerate(a.box)}, fault=trouble and trouble.record(), sim_s=round(n * TICK, 2),
                wall_s=round(wall, 2), real_time_factor=round(n * TICK / wall, 4), late_resets=late,
                cmd_vel_received=ros.cmd_count, scan_ms_max=round(scan_ms, 2), rays_on_own_body=own_hits, joints=names), video


def main():
    a = args()
    ros_env(a.out, a.peer, a.domain)
    # stop은 지우지 않는다: WSL 쪽이 먼저 실패해 만들어 둔 것이면 바로 끝나야 GPU 잠금을 오래 쥐지 않는다
    for old in ("bridge.json", "truth.csv"):  # 앞 판 결과가 남지 않게
        (a.out / old).unlink(missing_ok=True)
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not a.gui})
    code = 1
    try:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.ros2.bridge")
        app.update()
        result, video = run(a, app)
        (a.out / "bridge.json").write_text(json.dumps(result, indent=1), encoding="utf-8")
        print(f"[robot_bridge] {result}", flush=True)
        if video:  # 묶는 데 오래 걸릴 수 있어 bridge.json 뒤에 한다(WSL 쪽 판정은 그것을 30 s만 기다린다)
            (a.out / "video.txt").write_text(VIDEO_NOTE.format(a.fault) if a.fault else "", encoding="utf-8")
            print(f"[robot_bridge] video {'made' if video.close() else 'FAILED'}, {video.count} frames", flush=True)
        code = 0
    except Exception:
        import traceback

        traceback.print_exc()
    app.close(exit_code=code)


if __name__ == "__main__":
    main()
