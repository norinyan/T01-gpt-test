"""真实 local_node 的同帧精检、保守回退和碰撞快照回归；只在本机隔离域运行。"""
import os
import copy
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np
import rclpy
import yaml
from map_fixture import write_pcd
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from mapping_interfaces.msg import Obstacle, ObstacleArray
from nav_msgs.msg import Odometry, Path as PathMessage
from planning_interfaces.msg import LocalStatus
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray


class FineObstacleRuntime(unittest.TestCase):
    def test_pairing_real_near_points_fallback_and_debug_snapshot(self):
        with patch.dict(os.environ,ROS_DOMAIN_ID='92',ROS_LOCALHOST_ONLY='1',RMW_IMPLEMENTATION='rmw_fastrtps_cpp'),tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);config=root/'config/planning';maps=root/'resource/pncmaps'
            shutil.copytree(Path(get_package_share_directory('bringup'))/'config/planning',config)
            # This test isolates dynamic fine-point pairing, with fresh odometry
            # but no static-perception publisher.
            local=yaml.safe_load((config/'local.yaml').read_text())
            local['obstacles']['require_static_perception']=False
            (config/'local.yaml').write_text(yaml.safe_dump(local))
            maps.mkdir(parents=True)
            grid=np.zeros((4,1,141,141),dtype='<f4');grid[2]=3.
            far=np.array([[7.,7.,1.]],dtype='<f4');(maps/'map.bin').write_bytes(grid.tobytes()+far.tobytes())
            (maps/'map.yaml').write_text(yaml.safe_dump({'format_version':3,'frame_id':'world','resolution':.1,
                'center':[0.,0.],'size':{'nx':141,'ny':141,'layers':1},'slices':{'h0':-1.,'dh':.5},
                'data':{'file':'map.bin','dtype':'float32_le','order':['item','layer','x','y'],
                        'items':['cost','ground','ceiling','trav']},
                'obstacles':{'count':1,'fields':['x','y','z'],'offset_bytes':grid.nbytes},
                'layer_floor':[''],'provenance':{}}))
            write_pcd(maps/'ground.pcd',((x/10.,y/10.,0.) for x in range(-70,71) for y in range(-70,71)))
            write_pcd(maps/'obstacles.pcd',[(7.,7.,1.)])
            rclpy.init();node=rclpy.create_node('fine_obstacle_fixture')
            latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            commands=[];statuses=[];debug=[]
            node.create_subscription(Twist,'/fine_obstacles/cmd_vel',commands.append,10)
            node.create_subscription(LocalStatus,'/local_planning/status',statuses.append,10)
            node.create_subscription(MarkerArray,'/planning/local_obstacles',debug.append,latched)
            odom=node.create_publisher(Odometry,'/fusion_odom',10)
            routes=node.create_publisher(PathMessage,'/planning/global_path',latched)
            metadata=node.create_publisher(ObstacleArray,'/map_builder/dynamic_obstacles',10)
            fine=node.create_publisher(PointCloud2,'/map_builder/dynamic_occupied_points',10)
            broadcaster=StaticTransformBroadcaster(node)
            footprint=TransformStamped();footprint.header.frame_id='base_link';footprint.child_frame_id='base_footprint'
            footprint.transform.translation.z=-.32617;footprint.transform.rotation.w=1.;broadcaster.sendTransform(footprint)
            fields=[PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1) for i,name in enumerate(('x','y','z'))]
            fields.append(PointField(name='label',offset=12,datatype=PointField.UINT32,count=1))
            mode='coarse';last_publish=0.;last_pair=None

            def pair(kind):
                header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world')
                array=ObstacleArray();array.header=header;array.observation_valid=True
                ids={'coarse':400,'fine':410,'fine_after':411,'bad_label':420,'bad_count':421,
                     'wrong_stamp':422,'empty_cloud':423,'bad_layout':424,'moving':425,'near':430}
                item=Obstacle();item.cluster_id=ids[kind]
                item.classification=Obstacle.DYNAMIC;item.bbox_center.z=.8
                item.dimensions.x=item.dimensions.y=1.6;item.dimensions.z=.1
                points=[(.8,.8,.8,0),(-.8,-.8,.8,0)]
                if kind=='near':points.append((.1,.1,.8,0)) # inside the current T01 physical body
                if kind=='bad_label':points[0]=(.8,.8,.8,99)
                item.point_count=len(points)+(1 if kind=='bad_count' else 0)
                if kind=='moving':item.velocity_known=True;item.velocity.x=.1
                array.obstacles=[item]
                cloud=point_cloud2.create_cloud(copy.deepcopy(header),copy.deepcopy(fields),points)
                if kind=='wrong_stamp':cloud.header.stamp.nanosec=(cloud.header.stamp.nanosec+1000000)%1000000000
                if kind=='empty_cloud':cloud=point_cloud2.create_cloud(copy.deepcopy(header),copy.deepcopy(fields),[])
                if kind=='bad_layout':cloud.fields[0].offset=1  # 非对齐字段不能进入原生浮点迭代器。
                return array,cloud

            def spin(duration):
                nonlocal last_publish,last_pair
                until=time.monotonic()+duration
                while time.monotonic()<until:
                    message=Odometry();message.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world')
                    message.child_frame_id='base_link';message.pose.pose.position.z=.32617;message.pose.pose.orientation.w=1.;odom.publish(message)
                    if mode!='quiet' and time.monotonic()-last_publish>.1:
                        last_pair=pair(mode);array,cloud=last_pair
                        if mode in ['fine','near']:fine.publish(cloud)  # 点云先到。
                        metadata.publish(array)
                        if mode in ['fine_after','bad_label','bad_count','wrong_stamp','empty_cloud','bad_layout','moving']:fine.publish(cloud)
                        last_publish=time.monotonic()
                    rclpy.spin_once(node,timeout_sec=.01)

            def wait(predicate,label,timeout=4.):
                until=time.monotonic()+timeout
                while not predicate() and time.monotonic()<until:spin(.04)
                self.assertTrue(predicate(),label+'\n'+log_path.read_text()[-3500:])

            log_path=root/'node.log'
            with log_path.open('w') as log:
                process=subprocess.Popen(['ros2','run','local_planning','local_node','--ros-args',
                    '-p','config_dir:='+str(config),'-p','maps_dir:='+str(maps),'-p','robot_type:=T01PA002',
                    '-p','base_height_from_tf:=true','-p','require_navigation_mode:=false',
                    '-r','/cmd_vel:=/fine_obstacles/cmd_vel'],stdout=log,stderr=log,start_new_session=True)
                try:
                    spin(.8)
                    route=PathMessage();route.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world')
                    for i in range(41):
                        pose=PoseStamped();pose.header=route.header;pose.pose.position.x=i*.05;pose.pose.position.z=.32617;pose.pose.orientation.w=1.;route.poses.append(pose)
                    routes.publish(route)
                    wait(lambda:any('动态框侵入车体' in x.reason for x in statuses),'缺少精检时没有按粗框保护')
                    self.assertFalse(any(abs(m.linear.x)>.001 for m in commands))
                    mode='fine';commands.clear()
                    wait(lambda:any(m.linear.x>.01 for m in commands),'实际点远离车身，但 AABB 空隙仍阻断规划')
                    mode='fine_after';commands.clear();statuses.clear();spin(1.)
                    self.assertTrue(any(m.linear.x>.01 for m in commands),'反向到达顺序没有配对')
                    self.assertFalse(any('动态框侵入车体 id=411' in m.reason for m in statuses),
                                     '同帧精检已经到达，却仍按粗框阻断')
                    for invalid in ['bad_label','bad_count','wrong_stamp','empty_cloud','bad_layout','moving']:
                        mode=invalid;statuses.clear();commands.clear()
                        index={'bad_label':420,'bad_count':421,'wrong_stamp':422,'empty_cloud':423,'bad_layout':424,'moving':425}[invalid]
                        wait(lambda:any('动态框侵入车体 id='+str(index) in x.reason for x in statuses),'损坏精检没有保守回退：'+invalid)
                        wait(lambda:commands and abs(commands[-1].linear.x)<.001,'回退到真实阻挡框后没有制动')
                    # 粗框先使用，稍后到达的同帧精检仍应升级；不能因此改写原观测时间。
                    mode='quiet';array,cloud=pair('fine');metadata.publish(array);spin(.12);fine.publish(cloud)
                    commands.clear();wait(lambda:any(m.linear.x>.001 for m in commands),'较晚到达的同帧精检未升级')
                    mode='near';statuses.clear();debug.clear()
                    wait(lambda:any('新增占据点侵入车体 id=430' in x.reason for x in statuses),'真实近点被错误放行')
                    wait(lambda:any(any(m.ns=='dynamic' and m.header.frame_id=='world' for m in packet.markers)
                                    for packet in debug),'没有发布当前障碍快照')
                    mode='quiet';empty=ObstacleArray();empty.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world');empty.observation_valid=True;metadata.publish(empty)
                    debug.clear();spin(5.3)
                    self.assertTrue(debug and all(m.action==m.DELETEALL for m in debug[-1].markers),'旧障碍快照未清除，会误导晚订阅的 RViz')
                    self.assertIsNone(process.poll(),log_path.read_text()[-3000:])
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid,signal.SIGINT)
                        try:process.wait(timeout=10)
                        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
                    node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':unittest.main()
