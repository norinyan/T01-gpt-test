"""真实局部节点验证可选感知、3 秒保留和过期清理；仅使用 localhost 隔离域。"""
import math
import os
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
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from mapping_interfaces.msg import Obstacle, ObstacleArray
from nav_msgs.msg import Odometry, Path as PathMessage
from planning_interfaces.msg import LocalStatus
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray


class OptionalObstaclesTest(unittest.TestCase):
    # 测试直接运行时也固定隔离域，不能向开发环境或机器人注入模拟定位/路径。
    @patch.dict(os.environ, ROS_DOMAIN_ID='89', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    def test_missing_stream_can_navigate_and_both_obstacle_layers_expire_after_three_seconds(self):
        with tempfile.TemporaryDirectory() as temporary, tempfile.TemporaryFile(mode='w+') as log:
            root=Path(temporary);config=root/'config/planning';maps=root/'resource/pncmaps'
            shutil.copytree(Path(get_package_share_directory('bringup'))/'config/planning',config)
            policy=yaml.safe_load((config/'local.yaml').read_text())['obstacles']
            self.assertFalse(policy['require_static_perception'])
            self.assertEqual(policy['static_timeout'],3.);self.assertEqual(policy['obstacle_timeout'],3.)
            maps.mkdir(parents=True)
            grid=np.zeros((4,1,141,141),dtype='<f4');grid[2]=3.
            far=np.array([[7.,7.,1.]],dtype='<f4');(maps/'map.bin').write_bytes(grid.tobytes()+far.tobytes())
            (maps/'map.yaml').write_text(yaml.safe_dump({'format_version':3,'frame_id':'world',
                'resolution':.1,'center':[0.,0.],'size':{'nx':141,'ny':141,'layers':1},
                'slices':{'h0':-1.,'dh':.5},'data':{'file':'map.bin','dtype':'float32_le'},
                'obstacles':{'count':1},'layer_floor':[''],'provenance':{}}))
            rclpy.init();node=rclpy.create_node('optional_obstacle_fixture')
            latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            commands=[];markers=[];statuses=[]
            node.create_subscription(Twist,'/optional_obstacles/cmd_vel',commands.append,10)
            node.create_subscription(MarkerArray,'/planning/local_obstacles',markers.append,latched)
            node.create_subscription(LocalStatus,'/local_planning/status',statuses.append,10)
            odom=node.create_publisher(Odometry,'/fusion_odom',10)
            path=node.create_publisher(PathMessage,'/planning/global_path',latched)
            clouds=node.create_publisher(PointCloud2,policy['static_points_topic'],10)
            flags=node.create_publisher(ObstacleArray,policy['static_status_topic'],10)
            boxes=node.create_publisher(ObstacleArray,policy['dynamic_topic'],10)
            broadcaster=StaticTransformBroadcaster(node)
            footprint=TransformStamped();footprint.header.frame_id='base_link';footprint.child_frame_id='base_footprint'
            footprint.transform.translation.z=-.32617;footprint.transform.rotation.w=1.
            broadcaster.sendTransform(footprint)
            environment=dict(os.environ,T01_SN='T01PA00200001')
            process=subprocess.Popen(['ros2','run','local_planning','local_node','--ros-args',
                '-p','require_navigation_mode:=false','-p','config_dir:='+str(config),'-p','maps_dir:='+str(maps),
                '-p','robot_type:=T01PA002','-p','base_height_from_tf:=true',
                '-r','/cmd_vel:=/optional_obstacles/cmd_vel'],env=environment,stdout=log,stderr=log,start_new_session=True)

            def spin(duration,obstacles=False):
                until=time.monotonic()+duration
                while time.monotonic()<until:
                    stamp=node.get_clock().now().to_msg()
                    msg=Odometry();msg.header=Header(stamp=stamp,frame_id='world');msg.child_frame_id='base_link'
                    msg.pose.pose.position.z=.32617;msg.pose.pose.orientation.w=1.;odom.publish(msg)
                    if obstacles:
                        header=Header(stamp=stamp,frame_id='world')
                        clouds.publish(point_cloud2.create_cloud_xyz32(header,[(1.,1.,.5)]))
                        flag=ObstacleArray();flag.header=header;flag.observation_valid=True;flags.publish(flag)
                        array=ObstacleArray();array.header=header;array.observation_valid=True
                        item=Obstacle();item.cluster_id=1;item.classification=Obstacle.DYNAMIC
                        item.bbox_center.x=1.;item.bbox_center.y=-1.;item.bbox_center.z=.5
                        item.dimensions.x=item.dimensions.y=item.dimensions.z=.2
                        array.obstacles=[item];boxes.publish(array)
                    rclpy.spin_once(node,timeout_sec=.01)

            def visible(namespace):
                return bool(markers and any(m.ns==namespace and m.action==m.ADD for m in markers[-1].markers))

            try:
                spin(.8)
                route=PathMessage();route.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world')
                for i in range(41):
                    pose=PoseStamped();pose.header=route.header;pose.pose.position.x=.05*i;pose.pose.orientation.w=1.
                    route.poses.append(pose)
                path.publish(route);spin(2.)
                self.assertTrue(any(m.linear.x>.01 for m in commands),'无障碍物流时没有输出导航指令')
                spin(.4,True)
                self.assertTrue(visible('live_static_points'));self.assertTrue(visible('dynamic_obstacles'))
                spin(2.5)
                self.assertTrue(visible('live_static_points'));self.assertTrue(visible('dynamic_obstacles'))
                spin(.8)
                self.assertFalse(visible('live_static_points'));self.assertFalse(visible('dynamic_obstacles'))
                commands.clear();spin(1.)
                self.assertTrue(any(m.linear.x>.01 for m in commands),'旧障碍过期后未继续规划')
                self.assertFalse(any('实时静态感知无有效帧' in m.reason for m in statuses))
                self.assertIsNone(process.poll())
            finally:
                if process.poll() is None:
                    os.killpg(process.pid,signal.SIGINT)
                    try:process.wait(timeout=10)
                    except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
                node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':unittest.main()
