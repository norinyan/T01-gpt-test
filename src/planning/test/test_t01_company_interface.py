#!/usr/bin/env python3
"""Isolated real-node interface smoke test; never starts a vehicle or simulator.

Source the newly compiled ROS installation, then run this file. All child
processes use DDS domain 217, localhost only, and a private command remapping.
This checks ROS contracts with stationary synthetic measurements, not tracking
quality or physical actuator response.
"""
import os

os.environ.update(ROS_DOMAIN_ID="217", ROS_LOCALHOST_ONLY="1")

import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import signal
import subprocess
import time
import traceback
import yaml

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from mapping_interfaces.msg import Obstacle, ObstacleArray
from nav_msgs.msg import Odometry, Path as PathMessage
from planning_interfaces.msg import LocalStatus
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import MarkerArray
from yy_msgs.msg import WheelFb, WheelFbArray


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def pcd(path, points):
    path.write_text(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n"
        + "".join(f"{x:.3f} {y:.3f} {z:.3f}\n" for x, y, z in points)
    )


class Smoke:
    def __init__(self, output, project):
        self.output, self.project = output, project
        self.checks, self.processes, self.logs = {}, [], []
        self.commands, self.paths, self.previews, self.statuses = [], [], [], []
        self.markers, self.headings, self.global_statuses = [], [], []
        self.mode, self.send_mode, self.send_odom = False, True, True
        self.send_wheels = False
        self.odom_v, self.odom_w = 0.0, 0.0
        self.sensor_velocity = 0.0
        self.next_inputs = 0.0
        self.node = rclpy.create_node("company_interface_smoke_217")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(Twist, "/planning/cmd_vel", self.on_command, 20)
        self.node.create_subscription(PathMessage, "/planning/global_path", self.paths.append, latched)
        self.node.create_subscription(PathMessage, "/planning/local_trajectory", self.previews.append, latched)
        self.motions = []
        self.node.create_subscription(PathMessage, "/planning/local_motion", self.motions.append, latched)
        self.node.create_subscription(MarkerArray, "/planning/local_obstacles", self.markers.append, latched)
        self.node.create_subscription(MarkerArray, "/planning/local_heading", self.headings.append, latched)
        self.node.create_subscription(LocalStatus, "/local_planning/status", self.statuses.append, 20)
        self.node.create_subscription(String, "/global_planning/status", self.global_statuses.append, latched)
        self.odom_pub = self.node.create_publisher(Odometry, "/test/fusion", 10)
        self.wheel_pub = self.node.create_publisher(WheelFbArray, "/wheel_status", 1)
        self.mode_pub = self.node.create_publisher(Bool, "/navigation/enabled", latched)
        self.goal_pub = self.node.create_publisher(PoseStamped, "/goal_pose", 10)
        self.cloud_pub = self.node.create_publisher(PointCloud2, "/map_builder/static_occupied_points", 10)
        self.static_pub = self.node.create_publisher(ObstacleArray, "/map_builder/static_obstacles", 10)
        self.dynamic_pub = self.node.create_publisher(ObstacleArray, "/map_builder/dynamic_obstacles", 10)
        self.tf = StaticTransformBroadcaster(self.node)
        self.replan = self.node.create_client(Trigger, "/global_node/replan")
        self.cancel = self.node.create_client(Trigger, "/global_node/cancel")

    def on_command(self, message):
        self.commands.append((time.monotonic(), message.linear.x, message.angular.z))

    def check(self, name, condition, detail=None):
        self.checks[name] = {"passed": bool(condition), "detail": detail}
        if not condition:
            raise AssertionError(f"{name}: {detail}")
        print("PASS", name, flush=True)

    def alive(self):
        for name, process in self.processes:
            if process.poll() is not None:
                raise RuntimeError(f"{name} exited: {process.returncode}; see {self.output / (name + '.log')}")

    def inputs(self):
        now = self.node.get_clock().now().to_msg()
        if self.send_mode:
            self.mode_pub.publish(Bool(data=self.mode))
        if self.send_odom:
            # base->IMU = (0.20,-0.10,0.94), yaw=pi/2. The desired base pose
            # is (0,0,0.538), yaw=0. Raw linear velocity is in WORLD; angular
            # velocity is in IMU. Include the IMU's rotational lever-arm term.
            odom = Odometry()
            odom.header = Header(stamp=now, frame_id="world")
            odom.child_frame_id = "imuMain_link"
            odom.pose.pose.position.x, odom.pose.pose.position.y = 0.20, -0.10
            odom.pose.pose.position.z = 0.538 + 0.94
            odom.pose.pose.orientation.z = math.sin(math.pi / 4)
            odom.pose.pose.orientation.w = math.cos(math.pi / 4)
            odom.twist.twist.linear.x = self.odom_v + 0.10 * self.odom_w
            odom.twist.twist.linear.y = 0.20 * self.odom_w
            odom.twist.twist.angular.z = self.odom_w
            self.odom_pub.publish(odom)
        if self.send_wheels:
            # Exercise the real DDS subscription and the 1 mm/s zero band.
            wheels = WheelFbArray()
            wheels.header = Header(stamp=now, frame_id="base_link")
            wheels.wheels = [WheelFb(name="right_wheel", vel_mps=-0.0008),
                             WheelFb(name="left_wheel", vel_mps=0.0008)]
            self.wheel_pub.publish(wheels)
        header = Header(stamp=now, frame_id="smoke_sensor")
        self.cloud_pub.publish(create_cloud_xyz32(header, [(1.0, 0.0, 0.5)]))
        static = ObstacleArray()
        static.header, static.observation_valid = header, True
        self.static_pub.publish(static)
        dynamic = ObstacleArray()
        dynamic.header, dynamic.observation_valid = header, True
        box = Obstacle()
        box.cluster_id = 7001
        box.bbox_center.x, box.bbox_center.z = 2.0, 0.5
        box.dimensions.x, box.dimensions.y, box.dimensions.z = 0.2, 0.4, 0.8
        box.velocity_known = True
        box.velocity.x = self.sensor_velocity
        dynamic.obstacles = [box]
        self.dynamic_pub.publish(dynamic)

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.alive()
            if time.monotonic() >= self.next_inputs:
                self.inputs()
                self.next_inputs = time.monotonic() + 0.04
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait(self, predicate, label, timeout=12.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            self.spin(0.025)
        if not predicate():
            recent = [{"state": m.state, "reason": m.reason} for m in self.statuses[-5:]]
            raise AssertionError(f"Timed out: {label}; local={recent}")

    def service(self, client):
        self.wait(lambda: client.service_is_ready(), "service discovery")
        future = client.call_async(Trigger.Request())
        self.wait(future.done, "service response")
        return future.result()

    def transforms(self):
        result = []
        for parent, child, translation, angle in [
            ("base_link", "imuMain_link", (0.20, -0.10, 0.94), math.pi / 2),
            ("base_link", "base_footprint", (0.0, 0.0, -0.538), 0.0),
            ("world", "smoke_sensor", (2.0, 1.0, 0.0), math.pi / 2),
        ]:
            transform = TransformStamped()
            transform.header = Header(stamp=self.node.get_clock().now().to_msg(), frame_id=parent)
            transform.child_frame_id = child
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = translation
            transform.transform.rotation.z = math.sin(angle / 2)
            transform.transform.rotation.w = math.cos(angle / 2)
            result.append(transform)
        self.tf.sendTransform(result)

    def goal(self, valid=True):
        goal = PoseStamped()
        goal.header.frame_id = "world"  # A zero timestamp remains supported.
        goal.pose.orientation.w = 1.0 if valid else 0.0
        goal.pose.position.x, goal.pose.position.z = 2.0, 0.538
        self.goal_pub.publish(goal)

    def nonempty_paths(self):
        return [path for path in self.paths if path.poses]

    def positive_since(self, since):
        return any(t >= since and v > 1e-5 for t, v, _ in self.commands)

    def zero_since(self, since):
        values = [(v, w) for t, v, w in self.commands if t >= since]
        return bool(values) and all(abs(v) <= 1e-10 and abs(w) <= 1e-10 for v, w in values)

    def arm(self):
        self.mode, self.send_mode = True, True
        self.spin(0.25)  # Deliver navigation authorization before asking for the newer path.
        previous = max((stamp_ns(p.header.stamp) for p in self.nonempty_paths()), default=0)
        response = self.service(self.replan)
        self.check("replan_accepts_current_goal", response.success, response.message)
        self.wait(lambda: any(stamp_ns(p.header.stamp) > previous for p in self.nonempty_paths()), "new path after authorization")
        since = time.monotonic()
        self.wait(lambda: self.positive_since(since), "nonzero isolated command", timeout=15.0)
        return since

    def start(self):
        config, maps = self.output / "config", self.output / "maps"
        config.mkdir()
        maps.mkdir()
        source = self.project / "deployment/bringup/config/planning"
        for name in ("robot.yaml", "global.yaml", "local.yaml"):
            shutil.copy2(source / name, config / name)
        # The live footprint TF, not the nominal YAML value, must set height.
        robot_file = config / "robot.yaml"
        robot = yaml.safe_load(robot_file.read_text())
        robot["robots"]["T01PA002"]["geometry"]["base_height"] = 0.32617
        robot_file.write_text(yaml.safe_dump(robot, sort_keys=False))
        pcd(maps / "ground.pcd", [(x / 10.0, y / 10.0, 0.0) for x in range(-50, 81) for y in range(-50, 61)])
        pcd(maps / "obstacles.pcd", [(7.0, 5.0, 0.5)])
        build_map = Path(get_package_prefix("global_planning")) / "lib/global_planning/build_map"
        subprocess.run([str(build_map), "--config", str(config), "--maps", str(maps),
                        "--robot-type", "T01PA002"], check=True, timeout=30,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        self.executables = {}
        environment = dict(os.environ, ROS_LOG_DIR=str(self.output / "ros_logs"), T01_SN="T01PA00200001")
        for package, executable in (("global_planning", "global_node"), ("local_planning", "local_node")):
            binary = Path(get_package_prefix(package)) / "lib" / package / executable
            if not binary.is_file():
                raise FileNotFoundError(binary)
            self.executables[executable] = str(binary)
            log = (self.output / (executable + ".log")).open("w")
            self.logs.append(log)
            command = [str(binary), "--ros-args", "-p", f"config_dir:={config}", "-p", f"maps_dir:={maps}",
                       "-p", "robot_type:=T01PA002", "-p", "base_height_from_tf:=true",
                       "-p", "require_navigation_mode:=true", "-r", "/fusion_odom:=/test/fusion"]
            if executable == "local_node":
                command += ["-r", "/cmd_vel:=/planning/cmd_vel"]
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, env=environment, start_new_session=True)
            self.processes.append((executable, process))

    def run(self):
        self.start()
        self.wait(lambda: len(self.node.get_subscriptions_info_by_topic("/test/fusion")) == 2, "both odometry subscribers", 25.0)
        self.check("both_nodes_use_remapped_fusion_odom", not self.node.get_subscriptions_info_by_topic("/fusion_odom"))
        self.check("no_real_command_publisher", not self.node.get_publishers_info_by_topic("/cmd_vel"))
        self.transforms()
        self.spin(0.7)
        # The continuity branch preserves a requested final yaw, so it rejects
        # a zero quaternion instead of silently inventing a heading.
        self.goal(valid=False)
        self.wait(lambda: any("invalid goal position or quaternion" in m.data for m in self.global_statuses),
                  "zero-quaternion goal rejection")
        self.check("zero_quaternion_goal_rejected", not self.nonempty_paths())
        self.goal()
        self.wait(lambda: bool(self.nonempty_paths()), "valid heading goal with zero timestamp")
        first = self.nonempty_paths()[-1].poses[0].pose
        self.check("raw_imu_pose_and_height_transformed", max(abs(first.position.x), abs(first.position.y), abs(first.position.z - 0.538)) < 1e-5,
                   {"start": [first.position.x, first.position.y, first.position.z]})
        self.check("valid_goal_with_zero_timestamp", True)
        self.wait(lambda: any(json.loads(m.data).get('task_id') for m in self.global_statuses), "global task identity")
        task = json.loads(self.global_statuses[-1].data)
        self.check("voice_global_ready_and_task_identity", task['ready'] and task['task_active'] and bool(task['task_id']))
        self.voice_task_id = task['task_id']
        self.wait(lambda: any(p.poses for p in self.previews) and any(p.poses for p in self.motions) and any(m.markers for m in self.headings), "manual local preview/motion/heading")
        manual = time.monotonic()
        preview_count = len(self.previews)
        self.spin(0.7)
        self.check("manual_preview_continues", len(self.previews) > preview_count)
        self.check("manual_commands_are_zero", self.zero_since(manual))

        # No coordinator is launched. An enable heartbeat alone must not authorize
        # the existing preview; only the explicit replan creates a newer path.
        self.mode = True
        armed = time.monotonic()
        self.spin(0.35)
        self.check("enable_waits_for_new_path", self.zero_since(armed + 0.10))
        self.arm()
        self.check("voice_task_identity_survives_replan", json.loads(self.global_statuses[-1].data)['task_id'] == self.voice_task_id)
        self.check("new_path_allows_isolated_command", True)
        self.mode = False
        b_pressed = time.monotonic()
        self.spin(0.25)
        zeros = [t for t, v, w in self.commands if t >= b_pressed and abs(v) < 1e-10 and abs(w) < 1e-10]
        self.check("B_zeroes_next_command", bool(zeros) and zeros[0] - b_pressed < 0.15 and self.zero_since(b_pressed + 0.10),
                   {"first_zero_delay": None if not zeros else zeros[0] - b_pressed})

        self.arm()
        self.send_mode = False
        heartbeat_lost = time.monotonic()
        self.spin(0.85)
        self.check("heartbeat_timeout_stops", self.zero_since(heartbeat_lost + 0.65))

        self.arm()
        self.send_odom = False
        odom_lost = time.monotonic()
        self.spin(1.8)
        self.check("odometry_timeout_brakes_to_zero", self.zero_since(odom_lost + 1.3),
                   {"last_local_reason": self.statuses[-1].reason if self.statuses else None})
        self.check("odometry_timeout_reported", any("等待新鲜定位" in m.reason for m in self.statuses[-10:]))

        def transformed_obstacles():
            for message in self.markers[-10:]:
                static = any(m.ns == "static" and any(abs(p.x - 2.0) < 1e-5 and abs(p.y - 2.0) < 1e-5 for p in m.points) for m in message.markers)
                dynamic = any(m.ns == "dynamic" and abs(m.pose.position.x - 2.0) < 1e-5 and abs(m.pose.position.y - 3.0) < 1e-5
                              and abs(m.scale.x - 0.4) < 1e-5 and abs(m.scale.y - 0.2) < 1e-5 for m in message.markers)
                if static and dynamic:
                    return True
            return False
        self.check("measurement_frame_static_and_dynamic_to_world", transformed_obstacles())
        types = {p.topic_type for p in self.node.get_publishers_info_by_topic("/local_planning/status")}
        self.check("LocalStatus_type_matches_main", types == {"planning_interfaces/msg/LocalStatus"}, sorted(types))
        # Restore fresh odometry with the observed reverse-looking bias.
        # The production node must actually receive wheel zeros over DDS.
        self.send_odom, self.send_wheels, self.odom_v = True, True, -0.06
        self.arm()
        expected = "measured_vw=(-0.0600,0.0000) motion_vw=(0.0000,0.0000)"
        self.wait(lambda: expected in (self.output / "local_node.log").read_text(),
                  "fresh wheel feedback overrides biased linear odometry", timeout=8.0)
        self.check("wheel_DDS_deadband_allows_start_with_biased_odometry", True)
        self.check("cancel_succeeds", self.service(self.cancel).success)
        response = self.service(self.replan)
        self.check("cancel_removes_goal_for_replan", not response.success and response.message == "No current goal", response.message)

    def close(self):
        for _, process in self.processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for _, process in self.processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for log in self.logs:
            log.close()
        self.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    project = Path(__file__).resolve().parents[1]
    output = args.output or project / "work/interface_checks" / ("smoke_" + time.strftime("%Y%m%d_%H%M%S"))
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    smoke = Smoke(output, project)
    result = {"domain": 217, "command_topic": "/planning/cmd_vel", "scope": "real-node ROS interface only; no vehicle/simulator/bridge",
              "robot_template_sha256": hashlib.sha256((project / "deployment/bringup/config/planning/robot.yaml").read_bytes()).hexdigest()}
    success = False
    try:
        smoke.run()
        success = True
    except Exception as error:
        result["error"] = str(error)
        result["traceback"] = traceback.format_exc()
        print(result["traceback"], flush=True)
    finally:
        result.update(passed=success, checks=smoke.checks, executables=getattr(smoke, "executables", {}),
                      command_count=len(smoke.commands), max_command_speed=max((v for _, v, _ in smoke.commands), default=0.0),
                      global_paths=len(smoke.nonempty_paths()), local_previews=len(smoke.previews),
                      latest_local_statuses=[{"state": m.state, "reason": m.reason} for m in smoke.statuses[-10:]])
        smoke.close()
        rclpy.shutdown()
        (output / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
        (output / "commands.json").write_text(json.dumps(smoke.commands) + "\n")
        print(json.dumps({"passed": success, "result": str(output / "result.json")}, ensure_ascii=False), flush=True)
    return 0 if success else 1


if __name__ == "__main__":
    raise SystemExit(main())
