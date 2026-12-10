#pragma once

#include <cmath>
#include <stdexcept>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>

namespace global_planning {

// PA002 由真实升降/轮心链提供离地高度；缺失、过期或非法 TF 不得回退阿克曼高度。
inline double footprintHeight(const nav_msgs::msg::Odometry& input, tf2_ros::Buffer& buffer) {
    const auto transform = buffer.lookupTransform("base_link", "base_footprint", tf2::TimePointZero);
    const double height = -transform.transform.translation.z;
    if (!std::isfinite(height) || height <= 0.) {
        throw std::invalid_argument("base_footprint TF 的离地高度必须为有限正数");
    }
    const auto stamp = rclcpp::Time(transform.header.stamp);
    // 静态 TF 的时间为零；动态高度必须有近期关节反馈，避免沿用失联前的升降状态。
    const double age = (rclcpp::Time(input.header.stamp) - stamp).seconds();
    if (stamp.nanoseconds() != 0 && (age > .5 || age < -.1)) {
        throw std::invalid_argument("base_footprint TF 已过期或超前，请检查 /joint_tf 与时间同步");
    }
    return height;
}

// Super-LIO/fusion 原始接口：IMU 位姿和线速度在 world，角速度在 IMU。
// 仅在规划入口换算，保持原始消息不变；旧 base_link 里程计仍可直接接入。
inline nav_msgs::msg::Odometry baseOdometry(const nav_msgs::msg::Odometry& input, tf2_ros::Buffer& buffer) {
    const auto& p = input.pose.pose.position;
    const auto& q = input.pose.pose.orientation;
    const auto& v = input.twist.twist.linear;
    const auto& w = input.twist.twist.angular;
    for (double value : {p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z}) {
        if (!std::isfinite(value)) {throw std::invalid_argument("定位含非有限值");}
    }
    tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    if (input.header.frame_id != "world" || !std::isfinite(rotation.length2()) || rotation.length2() < 1e-12) {
        throw std::invalid_argument("定位 world 坐标系或姿态无效");
    }
    if (input.child_frame_id == "base_link") {return input;}
    // Super-LIO 的旧输出未填写 child_frame_id，外置 IMU 沿用 imuMain_link。
    const auto frame = input.child_frame_id.empty() ? "imuMain_link" : input.child_frame_id;
    const auto mount = buffer.lookupTransform(frame, "base_link", tf2::TimePointZero);
    tf2::Transform imu_base;
    tf2::fromMsg(mount.transform, imu_base);
    const tf2::Transform world_imu(rotation.normalized(), tf2::Vector3(p.x, p.y, p.z));
    const tf2::Transform world_base = world_imu * imu_base;
    // 补偿 IMU→底盘原点的转动速度，再将 world 线速度转到 base_link。
    const tf2::Vector3 angular_imu(w.x, w.y, w.z);
    const auto velocity_world = tf2::Vector3(v.x, v.y, v.z) +
        world_imu.getBasis() * angular_imu.cross(imu_base.getOrigin());
    const auto linear_base = world_base.getBasis().transpose() * velocity_world;
    const auto angular_base = imu_base.getBasis().transpose() * angular_imu;
    nav_msgs::msg::Odometry output;
    output.header = input.header;
    output.child_frame_id = "base_link";
    tf2::toMsg(world_base, output.pose.pose);
    output.twist.twist.linear.x = linear_base.x();
    output.twist.twist.linear.y = linear_base.y();
    output.twist.twist.linear.z = linear_base.z();
    output.twist.twist.angular.x = angular_base.x();
    output.twist.twist.angular.y = angular_base.y();
    output.twist.twist.angular.z = angular_base.z();
    // shortcut: 当前原始定位未提供协方差；接入带协方差输出时需同步换算。
    return output;
}

}  // namespace global_planning
