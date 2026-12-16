import sys,math,time,numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
name,f=sys.argv[1:3]; ns='pode3'; D={k:[] for k in('odom','scan','cmd_vel','amcl_pose')}; tfo=[]; tfm=[]
r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=f,storage_id='mcap'),rosbag2_py.ConverterOptions('','')); ty={t.name:t.type for t in r.get_all_topics_and_types()}
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)); st=lambda h:h.stamp.sec+h.stamp.nanosec/1e9
while r.has_next():
    n,d,t=r.read_next(); t/=1e9; k=n.split('/')[-1]
    if k in D:
        m=deserialize_message(d,get_message(ty[n]))
        D[k].append((t,)+((m.linear.x,m.angular.z) if k=='cmd_vel' else (st(m.header),)))
    elif k=='tf':
        for g in deserialize_message(d,get_message(ty[n])).transforms:
            x=(t,st(g.header),g.transform.translation.x,g.transform.translation.y,yaw(g.transform.rotation))
            (tfm if g.child_frame_id.endswith('odom') else tfo if g.header.frame_id.endswith('odom') else []).append(x)
print('==',name,sorted(ty))
pc=lambda a:' '.join('%.1f'%v for v in np.percentile(a,[50,95,99,100]))
for k in('odom','scan','cmd_vel','amcl_pose'):
    a=np.array([x[:2] for x in D[k]]); 
    if len(a)<3: print(k,len(a)); continue
    g=np.diff(a[:,0])*1e3; g=g[g<2000] if k!='amcl_pose' else g[g<3000]
    print(f'{k:9s} n={len(a)} 간격ms p50/95/99/max {pc(g)}'+('' if k=='cmd_vel' else f' | 받은시각-찍힌시각 ms {pc((a[:,0]-a[:,1])*1e3)}'))
u=[tfm[0]]
for x in tfm:
    if abs(x[2]-u[-1][2])+abs(x[3]-u[-1][3])+abs(x[4]-u[-1][4])>1e-6: u.append(x)
g=np.diff([x[0] for x in u]); print(f'map->odom 바뀐 횟수 {len(u)}, 간격 s p50/95/99/max {pc(g[g<5]*10)} (x0.1)')
a=np.array(tfm); print('map->odom 찍힌시각-받은시각 ms',pc((a[:,1]-a[:,0])*1e3))
a=np.array(tfo); g=np.diff(a[:,0])*1e3; print(f'odom->base tf n={len(a)} 간격ms {pc(g[g<2000])} | 지연 {pc((a[:,0]-a[:,1])*1e3)}')
