"""Gazebo에 상자 둘을 놓거나(boxes) 로봇을 출발점에 놓고 AMCL을 맞춘다(back)"""
import os,sys,math,time
sys.path[:0]=["/opt/ros/jazzy/opt/gz_transport_vendor/lib/python","/opt/ros/jazzy/opt/gz_msgs_vendor/lib/python",os.environ["REPO"]+"/tools/nav_bench"]
import movers as mv
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node
n=Node(); cfg=mv.load(os.environ['RH']+'/../gz/scene.yaml')
if sys.argv[1]=='boxes':
    for k in ('demo_cart','demo_cart_hall'):
        m=cfg['movers'][k]; r=EntityFactory(); r.sdf=mv.sdf(m); r.pose.position.x,r.pose.position.y=m.path[0]; print(k,n.request('/world/arena/create',r,EntityFactory,Boolean,5000)[0])
else:
    r=Pose_V(); p=r.pose.add(); p.name='pode1'; p.position.x,p.position.y,p.position.z=.49,.625,.01; a=math.radians(110)/2; p.orientation.z,p.orientation.w=math.sin(a),math.cos(a)
    print('teleport',n.request('/world/arena/set_pose_vector',r,Pose_V,Boolean,2000)[0])
    import rclpy; from geometry_msgs.msg import PoseWithCovarianceStamped as P
    rclpy.init(); q=rclpy.create_node('e2e'); pub=q.create_publisher(P,'/pode1/initialpose',1); time.sleep(1)
    m=P(); m.header.frame_id='map'; m.pose.pose.position.x,m.pose.pose.position.y=.49,.625; m.pose.pose.orientation.z,m.pose.pose.orientation.w=math.sin(a),math.cos(a); m.pose.covariance[0]=m.pose.covariance[7]=.0025; m.pose.covariance[35]=.01
    for _ in range(3): pub.publish(m); time.sleep(1)
