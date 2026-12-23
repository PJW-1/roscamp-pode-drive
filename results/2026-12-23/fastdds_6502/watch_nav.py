"""가짜 Nav2(pode_fsm 시험의 FakeNav)를 따로 띄운다."""
import math, os, sys
sys.path[:0] = [os.environ["FSM_TEST"]]
import rclpy
from rclpy.executors import MultiThreadedExecutor
from fake_nav import FakeNav
rclpy.init(args=["--ros-args", "-r", "__ns:=/pode1", "-r", "/tf:=tf", "-r", "/tf_static:=tf_static"])
e = MultiThreadedExecutor(num_threads=8); e.add_node(FakeNav(start=(*[float(x) for x in os.environ.get("START", "0.35 1.55").split()], math.pi / 2), speed=float(os.environ.get("SPEED", "0.15")))); e.spin()
