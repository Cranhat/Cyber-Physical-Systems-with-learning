#pragma once

#include "robot_bridge/robot_link.hpp"

#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
#if __has_include(<tf2_ros/transform_broadcaster.hpp>)  // Jazzy (the .h headers are deprecated there)
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>
#else  // Humble
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#endif

#include <cmath>
#include <memory>
#include <string>

namespace robot_bridge
{

class RobotBridgeNode : public rclcpp::Node
{
public:
    RobotBridgeNode();
    ~RobotBridgeNode() override;

private:
    using DiagnosticStatus = diagnostic_msgs::msg::DiagnosticStatus;
    using Float32 = std_msgs::msg::Float32;
    using KeyValue = diagnostic_msgs::msg::KeyValue;
    using Trigger = std_srvs::srv::Trigger;

    void enqueue(const Command &command);
    // cancel / reboot / enter_debug service: sent at once, the robot's answer comes on ~/result
    rclcpp::Service<Trigger>::SharedPtr requestService(const std::string &name, CommandType type);
    void publishSettings(const Settings &settings);
    void publishStatus();
    void publishResult(const CommandResult &r);
    void publishRejected(const Command &command, const std::string &error);  // result with id 0, level ERROR
    void publishOdometry(const MotionFrame &m);  // integrates the robot estimates into a pose
    void addLidarFrame(const LiData &f);  // collects LD06 frames into one revolution
    void publishLaserMount();             // static TF base_link -> laser (needed by SLAM)
    // For the Isaac Lab model: velocity and heading from the robot's Kalman filter, pose from SLAM
    void publishModelInputs(const nav_msgs::msg::Odometry &o, double yaw);

    std::string odomFrame_, baseFrame_, lidarFrame_, mapFrame_;
    bool publishTf_ = true;
    bool haveMotion_ = false;
    uint64_t lastMotionTimeUs_ = 0;
    double lastYaw_ = 0.0;     // odom yaw of the last estimate
    double yawOffset_ = 0.0;   // odom yaw = robot heading (CCW) + offset: 0 at the first estimate
    double x_ = 0.0, y_ = 0.0;
    sensor_msgs::msg::LaserScan scan_;
    int lastStart_ = -1;
    int points_ = 0;

    rclcpp::Publisher<DiagnosticStatus>::SharedPtr statusPub_, resultPub_, settingsPub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odomPub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scanPub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocityPub_;
    rclcpp::Publisher<geometry_msgs::msg::QuaternionStamped>::SharedPtr headingPub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr posePub_;
    bool haveMapPose_ = true;  // false while there is no TF map -> base_link (logged once per change)
    rclcpp::Subscription<Float32>::SharedPtr moveSub_, rotateSub_;
    rclcpp::Subscription<KeyValue>::SharedPtr configureSub_;
    rclcpp::Service<Trigger>::SharedPtr clearSrv_, cancelSrv_, rebootSrv_, debugSrv_;
    rclcpp::TimerBase::SharedPtr statusTimer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> staticTf_;
    std::unique_ptr<tf2_ros::Buffer> tfBuffer_;
    std::unique_ptr<tf2_ros::TransformListener> tfListener_;
    std::unique_ptr<RobotLink> link_;
};

}  // namespace robot_bridge
