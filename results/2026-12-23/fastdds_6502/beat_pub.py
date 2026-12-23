"""관제 자리: heartbeat만 5 Hz로 낸다."""
import rclpy
from pode_fsm.contract import default_contract_path, load_contract, to_ros_qos
from std_msgs.msg import Header
rclpy.init(); n = rclpy.create_node("beat_pub"); c = load_contract(default_contract_path())
p = n.create_publisher(Header, c.name("heartbeat"), to_ros_qos(c.qos("heartbeat")))
n.create_timer(0.2, lambda: p.publish(Header(frame_id="fleet_manager"))); rclpy.spin(n)
