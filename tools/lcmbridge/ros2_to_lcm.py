#!/usr/bin/env python3
"""迁移自 botnav/lcm_to_ros2；按收到的速度消息转发，默认仅演练。"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import lcm
import time
from gamepad_pkg import gamepad_lcmt

class ROS2LCMBridge(Node):
    def __init__(self):
        super().__init__("ros2_lcm_bridge")
        self.cmd_vel_topic = self.declare_parameter("cmd_vel_topic", "/cmd_vel").value
        lcm_url = self.declare_parameter("lcm_url", "udpm://239.255.76.67:7667?ttl=2").value
        self.navigation_channel = self.declare_parameter("navigation_channel", "NAVIGATION_CHANNEL").value
        self.dry_run = self.declare_parameter("dry_run", True).value
        if not all((self.cmd_vel_topic, lcm_url, self.navigation_channel)):
            raise ValueError("Topic, LCM URL and channel must be nonempty")
        # 演练模式不创建 LCM 总线，连零速度帧也不发送到真实底盘。
        self.lc = None if self.dry_run else lcm.LCM(lcm_url)
        self.last_sent_was_zero = True
        self.last_log_monotonic = 0.0

        self.create_subscription(Twist, self.cmd_vel_topic, self.update_cmd, 1)
        self.get_logger().info(
            f"ROS2->LCM桥启动 | dry_run={self.dry_run} | 订阅: {self.cmd_vel_topic} "
            f"| URL: {lcm_url} | 通道: {self.navigation_channel}"
        )

    def update_cmd(self, msg):
        received_at = time.monotonic()
        # LCM 轴字段是 float32；非法输入清除上一次非零命令。
        if not all(math.isfinite(value) and abs(value) <= 3.4028234663852886e38
                   for value in (msg.linear.x, msg.linear.y, msg.angular.z)):
            self.get_logger().warning("非法速度输入，转换为零速度帧")
            msg = Twist()
        if self.is_zero_cmd(msg) and self.last_sent_was_zero:
            return
        self.publish_lcm(msg, received_at)

    def is_zero_cmd(self, cmd_vel):
        return (
            abs(cmd_vel.linear.x) < 1e-4
            and abs(cmd_vel.linear.y) < 1e-4
            and abs(cmd_vel.angular.z) < 1e-4
        )

    def publish_lcm(self, cmd_vel, received_at):
        data = gamepad_lcmt()
        data.leftStickAnalog[0] = cmd_vel.linear.y
        data.leftStickAnalog[1] = cmd_vel.linear.x
        data.rightStickAnalog[0] = -1*cmd_vel.angular.z
        data.leftTriggerAnalog = data.rightTriggerAnalog = 0.5
        payload = data.encode()
        if self.lc is not None:
            self.lc.publish(self.navigation_channel, payload)
        self.last_sent_was_zero = self.is_zero_cmd(cmd_vel)

        # 每秒打印1次，避免刷屏
        now = time.monotonic()
        if now - self.last_log_monotonic >= 1.0:
            delay_text = f"{(now - received_at) * 1000:.0f}ms"
            print(
                f"{'演练' if self.dry_run else '发送'}速度: topic={self.cmd_vel_topic} x={cmd_vel.linear.x:.2f} "
                f"w={cmd_vel.angular.z:.2f} delay={delay_text}",
                flush=True,
            )
            self.last_log_monotonic = now

def main():
    rclpy.init()
    node = None
    try:
        node = ROS2LCMBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            # 正式转发时退出立即清零；异常断链仍由底盘 0.5 秒看门狗停车。
            if node is not None and node.lc is not None and not node.last_sent_was_zero:
                node.lc.publish(node.navigation_channel, gamepad_lcmt().encode())
        finally:
            if node is not None:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

if __name__ == "__main__":
    main()
