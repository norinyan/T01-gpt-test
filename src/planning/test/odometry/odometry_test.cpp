// 使用真实 TF Buffer 核验 Super-LIO/fusion 输入约定及刚体原点换算。
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include "global_planning/odometry.h"
#include <limits>

using Eigen::Quaterniond;
using Eigen::Vector3d;

class OdometryTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
    static void TearDownTestSuite() {rclcpp::shutdown();}
    void mount(const Vector3d& offset, const Quaterniond& q = Quaterniond::Identity()) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.frame_id = "imuMain_link";
        tf.child_frame_id = "base_link";
        tf.transform.translation.x = offset.x();
        tf.transform.translation.y = offset.y();
        tf.transform.translation.z = offset.z();
        tf.transform.rotation.x = q.x(); tf.transform.rotation.y = q.y();
        tf.transform.rotation.z = q.z(); tf.transform.rotation.w = q.w();
        ASSERT_TRUE(buffer_.setTransform(tf, "calibration", true));
    }
    // 与 PA002 相同方向：base_link → base_footprint 的 Z 为负离地高度。
    void footprint(double height, int stamp = 0) {
        geometry_msgs::msg::TransformStamped tf;
        tf.header.frame_id = "base_link"; tf.child_frame_id = "base_footprint";
        tf.header.stamp.sec = stamp;
        tf.transform.translation.z = -height;
        tf.transform.rotation.w = 1.;
        ASSERT_TRUE(buffer_.setTransform(tf, "wheel_contact", stamp == 0));
    }
    nav_msgs::msg::Odometry state(const Vector3d& p, const Quaterniond& q,
                                 const Vector3d& v, const Vector3d& w = Vector3d::Zero()) {
        nav_msgs::msg::Odometry raw;
        raw.header.frame_id = "world"; raw.header.stamp.sec = 123;
        raw.child_frame_id = "imuMain_link";
        raw.pose.pose.position.x = p.x(); raw.pose.pose.position.y = p.y(); raw.pose.pose.position.z = p.z();
        raw.pose.pose.orientation.x = q.x(); raw.pose.pose.orientation.y = q.y();
        raw.pose.pose.orientation.z = q.z(); raw.pose.pose.orientation.w = q.w();
        raw.twist.twist.linear.x = v.x(); raw.twist.twist.linear.y = v.y(); raw.twist.twist.linear.z = v.z();
        raw.twist.twist.angular.x = w.x(); raw.twist.twist.angular.y = w.y(); raw.twist.twist.angular.z = w.z();
        return raw;
    }
    void near(const Vector3d& expected, const geometry_msgs::msg::Vector3& actual) {
        EXPECT_NEAR(expected.x(), actual.x, 1e-8);
        EXPECT_NEAR(expected.y(), actual.y, 1e-8);
        EXPECT_NEAR(expected.z(), actual.z, 1e-8);
    }
    tf2_ros::Buffer buffer_{std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME)};
};

TEST_F(OdometryTest, IdentityPreservesPoseTimeAndVelocities) {
    mount(Vector3d::Zero());
    const auto raw = state({1., 2., 3.}, Quaterniond::Identity(), {.4, -.1, .2}, {.1, .2, .3});
    const auto converted = global_planning::baseOdometry(raw, buffer_);
    EXPECT_EQ(converted.header, raw.header);
    EXPECT_EQ(converted.child_frame_id, "base_link");
    EXPECT_EQ(converted.pose, raw.pose);
    near({.4, -.1, .2}, converted.twist.twist.linear);
    near({.1, .2, .3}, converted.twist.twist.angular);
}

TEST_F(OdometryTest, WorldVelocityAt90DegreesBecomesForwardVelocity) {
    mount(Vector3d::Zero());
    const auto raw = state(Vector3d::Zero(), Quaterniond(Eigen::AngleAxisd(M_PI / 2, Vector3d::UnitZ())),
                           {0., 1., 0.}, {0., 0., .2});
    const auto converted = global_planning::baseOdometry(raw, buffer_);
    near({1., 0., 0.}, converted.twist.twist.linear);
    near({0., 0., .2}, converted.twist.twist.angular);
    // 输入消息仍保持 Super-LIO 的 world 系线速度，不能被转换函数改写。
    EXPECT_DOUBLE_EQ(raw.twist.twist.linear.x, 0.);
    EXPECT_DOUBLE_EQ(raw.twist.twist.linear.y, 1.);
}

TEST_F(OdometryTest, AckermannHeightAndLegacyEmptyChild) {
    mount({0., 0., -.94});
    auto raw = state({2., 3., .986}, Quaterniond::Identity(), {.5, 0., 0.});
    raw.child_frame_id.clear();
    const auto converted = global_planning::baseOdometry(raw, buffer_);
    EXPECT_NEAR(converted.pose.pose.position.z, .046, 1e-10);
    EXPECT_DOUBLE_EQ(converted.pose.pose.position.x, 2.);
    near({.5, 0., 0.}, converted.twist.twist.linear);
}

TEST_F(OdometryTest, RotatedMountAndLeverArmMatchIndependentPoseDerivative) {
    const Vector3d offset(.4, -.2, -.94), p(1., 2., 3.), v(.3, .7, -.2), w(.1, -.2, .3);
    const Quaterniond wi = Eigen::AngleAxisd(1.1, Vector3d::UnitZ()) *
        Eigen::AngleAxisd(-.3, Vector3d::UnitY()) * Eigen::AngleAxisd(.2, Vector3d::UnitX());
    const Quaterniond ib = Eigen::AngleAxisd(.4, Vector3d::UnitX()) * Eigen::AngleAxisd(-.2, Vector3d::UnitZ());
    mount(offset, ib);
    const auto converted = global_planning::baseOdometry(state(p, wi, v, w), buffer_);
    // 中心差分刚体位姿，不重复实现被测函数的叉乘速度公式。
    constexpr double dt = 1e-5;
    const Quaterniond plus = wi * Quaterniond(Eigen::AngleAxisd(w.norm() * dt, w.normalized()));
    const Quaterniond minus = wi * Quaterniond(Eigen::AngleAxisd(-w.norm() * dt, w.normalized()));
    const Vector3d world_v = ((p + v * dt + plus * offset) - (p - v * dt + minus * offset)) / (2 * dt);
    const Quaterniond wb = wi * ib;
    near(wb.conjugate() * world_v, converted.twist.twist.linear);
    near(ib.conjugate() * w, converted.twist.twist.angular);
    const auto& actual = converted.pose.pose;
    EXPECT_NEAR((p + wi * offset - Vector3d(actual.position.x, actual.position.y, actual.position.z)).norm(), 0., 1e-8);
    EXPECT_NEAR(wb.angularDistance(Quaterniond(actual.orientation.w, actual.orientation.x,
                                             actual.orientation.y, actual.orientation.z)), 0., 1e-8);
}

TEST_F(OdometryTest, AlreadyConvertedBaseOdometryNeedsNoTf) {
    auto raw = state({1., 2., .046}, Quaterniond::Identity(), {.5, 0., 0.});
    raw.child_frame_id = "base_link";
    raw.pose.covariance[0] = .1;
    EXPECT_EQ(global_planning::baseOdometry(raw, buffer_), raw);
}

TEST_F(OdometryTest, MissingTfFailsAndAvailableTfRecovers) {
    const auto raw = state({0., 0., .94}, Quaterniond::Identity(), Vector3d::Zero());
    EXPECT_THROW(global_planning::baseOdometry(raw, buffer_), tf2::TransformException);
    mount({0., 0., -.94});
    EXPECT_NEAR(global_planning::baseOdometry(raw, buffer_).pose.pose.position.z, 0., 1e-10);
}

TEST_F(OdometryTest, InvalidStatesAreRejected) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(global_planning::baseOdometry(state({nan, 0., 0.}, Quaterniond::Identity(), Vector3d::Zero()), buffer_), std::invalid_argument);
    EXPECT_THROW(global_planning::baseOdometry(state(Vector3d::Zero(), Quaterniond(0., 0., 0., 0.), Vector3d::Zero()), buffer_), std::invalid_argument);
    EXPECT_THROW(global_planning::baseOdometry(state(Vector3d::Zero(), Quaterniond::Identity(), {0., nan, 0.}), buffer_), std::invalid_argument);
}

TEST_F(OdometryTest, FootprintHeightRequiresRealTfAndTracksLift) {
    auto raw = state(Vector3d::Zero(), Quaterniond::Identity(), Vector3d::Zero());
    EXPECT_THROW(global_planning::footprintHeight(raw, buffer_), tf2::TransformException);
    footprint(.32617, 123);
    EXPECT_NEAR(global_planning::footprintHeight(raw, buffer_), .32617, 1e-10);
    footprint(.42617, 124);
    raw.header.stamp.sec = 124;
    EXPECT_NEAR(global_planning::footprintHeight(raw, buffer_), .42617, 1e-10);
    raw.header.stamp.nanosec = 600000000;
    EXPECT_THROW(global_planning::footprintHeight(raw, buffer_), std::invalid_argument);
    raw.header.stamp.sec = 123; raw.header.stamp.nanosec = 0;
    EXPECT_THROW(global_planning::footprintHeight(raw, buffer_), std::invalid_argument);
}

TEST_F(OdometryTest, StaticFootprintHeightIsValidButNonpositiveHeightIsRejected) {
    const auto raw = state(Vector3d::Zero(), Quaterniond::Identity(), Vector3d::Zero());
    footprint(.32617);
    EXPECT_NEAR(global_planning::footprintHeight(raw, buffer_), .32617, 1e-10);
    footprint(0.);
    EXPECT_THROW(global_planning::footprintHeight(raw, buffer_), std::invalid_argument);
    footprint(-.1);
    EXPECT_THROW(global_planning::footprintHeight(raw, buffer_), std::invalid_argument);
}
