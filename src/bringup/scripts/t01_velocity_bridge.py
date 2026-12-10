#!/usr/bin/env python3
"""T01 导航速度转新版 vel_cmd；来源固定为导航，保留速度符号及物理单位。"""
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from yy_msgs.msg import Twist as VelocityCommand


class T01VelocityBridge(Node):
    def __init__(self, **kwargs):
        super().__init__('t01_velocity_bridge', **kwargs)
        self.input_topic = self.declare_parameter('input_topic', '/planning/cmd_vel').value
        self.output_topic = self.declare_parameter('output_topic', '/vel_cmd').value
        self.priority = self.declare_parameter('priority', 10).value
        self.timeout = self.declare_parameter('command_timeout', .5).value
        self.max_speed = self.declare_parameter('max_linear_speed', .4).value
        self.max_yaw_rate = self.declare_parameter('max_angular_speed', .6).value
        self.dry_run = self.declare_parameter('dry_run', True).value
        if not self.input_topic or not self.output_topic or self.input_topic == self.output_topic:
            raise ValueError('速度输入/输出话题必须非空且不同')
        if not isinstance(self.priority, int) or isinstance(self.priority, bool) or not 0 <= self.priority <= 100:
            raise ValueError('导航速度 priority 必须在 0～100 之间')
        if not all(math.isfinite(value) and value > 0 for value in (self.timeout, self.max_speed, self.max_yaw_rate)):
            raise ValueError('速度上限及 command_timeout 必须为有限正数')
        # 演练不创建底盘速度发布者，不能让退出清零或看门狗向真机发消息。
        self.publisher = None if self.dry_run else self.create_publisher(VelocityCommand, self.output_topic, 1)
        self.last_input = None
        self.active = False
        self.create_subscription(Twist, self.input_topic, self.receive, 1)
        self.create_timer(.1, self.check_timeout)
        self.get_logger().info(f'T01 导航速度：{self.input_topic} → {self.output_topic}；'
                               f'yy_msgs/Twist，source=1，priority={self.priority}，dry_run={self.dry_run}')

    def send(self, speed=0., yaw_rate=0.):
        message = VelocityCommand()
        message.source = '1'
        message.priority = self.priority
        message.linear.x, message.angular.z = speed, yaw_rate
        if self.publisher is not None:
            self.publisher.publish(message)
        self.active = speed != 0. or yaw_rate != 0.

    def receive(self, message):
        self.last_input = time.monotonic()
        values = (message.linear.x, message.linear.y, message.linear.z,
                  message.angular.x, message.angular.y, message.angular.z)
        # 差速只执行 X 线速度与 Z 角速度；非法输入立即清零，不裁剪成另一个运动请求。
        valid = (all(math.isfinite(value) for value in values) and
                 all(abs(value) <= 1e-9 for value in values[1:5]) and
                 abs(values[0]) <= self.max_speed + 1e-9 and
                 abs(values[5]) <= self.max_yaw_rate + 1e-9)
        if not valid:
            self.get_logger().warning('导航速度非有限、超限或含差速不支持的分量，发送零速度', throttle_duration_sec=2.)
        self.send(values[0] if valid else 0., values[5] if valid else 0.)

    def check_timeout(self):
        if self.publisher is None or self.last_input is None:
            return
        if self.active and time.monotonic() - self.last_input > self.timeout:
            self.send()
            self.get_logger().warning('规划速度输入超时，已发送零速度')
        if self.publisher.get_subscription_count() == 0:
            self.get_logger().warning(f'未发现 {self.output_topic} 运控订阅者，请核对底盘版本与速度接口', throttle_duration_sec=5.)


def main():
    rclpy.init()
    node = T01VelocityBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
