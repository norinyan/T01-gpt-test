"""桌面演示关节轨迹：只发布状态，不发布任何电机控制指令。"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def positions(names, elapsed):
    # 8 秒往返转腰、升降，其余关节为零；轨迹保持在 URDF 限位内。
    phase = 2 * math.pi * elapsed / 8.0
    values = {'body_yaw_Joint': 1.57 * math.sin(phase), 'body_up': -0.05 * (1 - math.cos(phase))}
    return [values.get(name, 0.0) for name in names]


def main():
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from ament_index_python.packages import get_package_share_directory

    class JointDemo(Node):
        def __init__(self):
            super().__init__('t01_joint_state_demo')
            model = Path(get_package_share_directory('robot_description')) / 'urdf/T01_20261013.urdf'
            self.names = [j.attrib['name'] for j in ET.parse(model).getroot().findall('joint') if j.attrib['type'] != 'fixed']
            # 与实车使用相同的标准状态话题，供已重映射的 RSP 生成运动 TF。
            self.publisher = self.create_publisher(JointState, '/joint_tf', 10)
            self.start = self.get_clock().now()
            self.timer = self.create_timer(0.02, self.publish_state)
            self.get_logger().info('桌面演示：50 Hz joint_tf，转腰和升降自动往返；未发送控制指令')

        def publish_state(self):
            now = self.get_clock().now()
            message = JointState()
            message.header.stamp = now.to_msg()
            message.name = self.names
            message.position = positions(self.names, (now - self.start).nanoseconds / 1e9)
            self.publisher.publish(message)

    rclpy.init()
    node = JointDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
