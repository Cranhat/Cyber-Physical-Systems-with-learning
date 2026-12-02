#include "robot_bridge/robot_bridge_node.hpp"

#include <limits>
#include <stdexcept>

namespace robot_bridge
{

RobotBridgeNode::RobotBridgeNode() : Node("robot_bridge")
{
    LinkConfig config;
    config.port = static_cast<uint16_t>(declare_parameter<int>("port", config.port));
    config.idle_timeout_s = declare_parameter<double>("idle_timeout", config.idle_timeout_s);
    config.drop_after_s = declare_parameter<double>("drop_after", config.drop_after_s);
    config.max_move_time_s = declare_parameter<double>("max_move_time", config.max_move_time_s);
    config.max_rotation_time_s = declare_parameter<double>("max_rotation_time", config.max_rotation_time_s);
    config.response_margin_s = declare_parameter<double>("response_margin", config.response_margin_s);
    config.max_queue = static_cast<std::size_t>(declare_parameter<int>("max_queue", 32));
    const int power = declare_parameter<int>("power_mode", config.power_mode);
    if (power < kMinPower || power > 255)
        throw std::invalid_argument("power_mode must be within " + std::to_string(kMinPower) + "..255");
    config.power_mode = static_cast<uint8_t>(power);
    odomFrame_ = declare_parameter<std::string>("odom_frame_id", "odom");
    baseFrame_ = declare_parameter<std::string>("base_frame_id", "base_link");
    lidarFrame_ = declare_parameter<std::string>("lidar_frame_id", "laser");
    publishTf_ = declare_parameter<bool>("publish_tf", true);
    mapFrame_ = declare_parameter<std::string>("map_frame_id", "map");

    statusPub_ = create_publisher<DiagnosticStatus>("~/status", rclcpp::QoS(1).transient_local());
    resultPub_ = create_publisher<DiagnosticStatus>("~/result", rclcpp::QoS(50).reliable());
    settingsPub_ = create_publisher<DiagnosticStatus>("~/settings", rclcpp::QoS(1).transient_local());
    odomPub_ = create_publisher<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS());
    scanPub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS());
    // Isaac Lab model inputs (the occupancy grid comes straight from slam_toolbox on /map)
    velocityPub_ = create_publisher<geometry_msgs::msg::TwistStamped>("~/velocity", 10);
    headingPub_ = create_publisher<geometry_msgs::msg::QuaternionStamped>("~/heading", 10);
    posePub_ = create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);

    moveSub_ = create_subscription<Float32>("~/move", 10, [this](const Float32 &m) {
        enqueue({CommandType::Move, m.data});
    });
    rotateSub_ = create_subscription<Float32>("~/rotate", 10, [this](const Float32 &m) {
        enqueue({CommandType::Rotate, m.data});
    });
    // value = raw bits "0x..." (the bits in brackets on ~/settings)
    configureSub_ = create_subscription<KeyValue>("~/configure", 10, [this](const KeyValue &kv) {
        std::string error;
        const uint32_t id = link_->configure(kv.key, kv.value, &error);
        if (id == 0)
            RCLCPP_ERROR(get_logger(), "configure %s rejected: %s", kv.key.c_str(), error.c_str());
        else
            RCLCPP_INFO(get_logger(), "sending configure #%u %s = %s", id, kv.key.c_str(), kv.value.c_str());
    });
    clearSrv_ = create_service<Trigger>(
        "~/clear_queue", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            response->success = true;
            response->message = "removed " + std::to_string(link_->clearQueue()) + " command(s)";
        });
    cancelSrv_ = requestService("~/cancel", CommandType::Cancel);
    rebootSrv_ = requestService("~/reboot", CommandType::Reboot);
    debugSrv_ = requestService("~/enter_debug", CommandType::EnterDebug);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    staticTf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    tfBuffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tfListener_ = std::make_unique<tf2_ros::TransformListener>(*tfBuffer_);
    publishLaserMount();
    statusTimer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() { publishStatus(); });

    link_ = std::make_unique<RobotLink>(config);
    link_->log = [this](bool warning, const std::string &m) {
        if (warning)
            RCLCPP_WARN(get_logger(), "%s", m.c_str());
        else
            RCLCPP_INFO(get_logger(), "%s", m.c_str());
    };
    link_->onResult = [this](const CommandResult &r) { publishResult(r); };
    link_->onSettings = [this](const Settings &settings) { publishSettings(settings); };
    link_->onMotion = [this](const MotionFrame &m) { publishOdometry(m); };
    link_->onLidar = [this](const LiData &f) { addLidarFrame(f); };
    link_->start();
}

RobotBridgeNode::~RobotBridgeNode() { link_->stop(); }  // stop the IO threads before publishers go away

void RobotBridgeNode::enqueue(const Command &command)
{
    std::string error;
    const uint32_t id = link_->enqueue(command, &error);
    if (id == 0)
    {
        RCLCPP_ERROR(get_logger(), "command rejected: %s", error.c_str());
        publishRejected(command, error);
    }
    else
        RCLCPP_INFO(get_logger(), "queued %s", RobotLink::describe({command.type, command.value, id}).c_str());
}

rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr RobotBridgeNode::requestService(const std::string &name,
                                                                                    CommandType type)
{
    return create_service<Trigger>(
        name, [this, type](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
            std::string error;
            const uint32_t id = link_->enqueue({type}, &error);
            response->success = id != 0;
            response->message = id != 0 ? "sent as request #" + std::to_string(id) + ", result on ~/result"
                                        : error;
            if (id == 0)
            {
                RCLCPP_ERROR(get_logger(), "%s rejected: %s", toString(type), error.c_str());
                publishRejected({type}, error);
            }
        });
}

void RobotBridgeNode::publishRejected(const Command &command, const std::string &error)
{
    CommandResult r;
    r.command = command;
    r.command.id = 0;  // never queued
    r.ok = false;
    r.reason = "rejected: " + error;
    publishResult(r);
}

// All robot settings after enter_debug
void RobotBridgeNode::publishSettings(const Settings &settings)
{
    DiagnosticStatus m;
    m.name = "robot_settings";
    m.level = DiagnosticStatus::OK;
    m.message = std::to_string(settings.size()) + " settings, change with ~/configure (robot uses them after reboot)";
    for (const auto &[key, bits] : settings)
    {
        KeyValue kv;
        kv.key = key;
        kv.value = formatSettingRaw(bits);
        m.values.push_back(kv);
    }
    settingsPub_->publish(m);
}

// One message per command: name = request id, level OK / ERROR, message = reason.
void RobotBridgeNode::publishResult(const CommandResult &r)
{
    DiagnosticStatus m;
    m.name = std::to_string(r.command.id);
    m.level = r.ok ? DiagnosticStatus::OK : DiagnosticStatus::ERROR;
    m.message = r.ok ? "succeeded" : r.reason;
    auto add = [&m](const std::string &key, const std::string &value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        m.values.push_back(kv);
    };
    add("id", std::to_string(r.command.id));
    add("type", toString(r.command.type));
    add("description", RobotLink::describe(r.command));
    if (isMotion(r.command.type))
    {
        add("value", std::to_string(r.command.value));
        add("power", std::to_string(r.command.power));
    }
    else if (r.command.type == CommandType::Configure)
    {
        add("key", r.command.key);
        add("value", formatSettingRaw(r.command.setting));
    }
    add("robot_time_ms", r.robot_time_ms ? std::to_string(*r.robot_time_ms) : "");
    resultPub_->publish(m);
}

void RobotBridgeNode::publishStatus()
{
    const LinkStatus s = link_->status();
    DiagnosticStatus m;
    m.name = "robot_bridge";
    m.hardware_id = s.peer;
    m.level = s.state == LinkState::Unresponsive                                        ? DiagnosticStatus::ERROR
              : s.state == LinkState::WaitingForConnection || s.rebooting                 ? DiagnosticStatus::WARN
              : s.robot_state == RobotState::Failure || s.robot_state == RobotState::Debug ? DiagnosticStatus::WARN
                                                                                            : DiagnosticStatus::OK;
    m.message = toString(s.state);
    auto add = [&m](const std::string &key, const std::string &value) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = value;
        m.values.push_back(kv);
    };
    add("robot_state", s.robot_state ? toString(*s.robot_state) : "");
    add("seconds_since_last_packet", std::to_string(s.seconds_since_last_packet));
    add("queue_length", std::to_string(s.queue_length));
    add("current_command", s.current_command ? RobotLink::describe(*s.current_command) : "");
    add("pending_requests", std::to_string(s.pending_requests));
    add("rebooting", s.rebooting ? "true" : "false");
    add("commands_sent", std::to_string(s.commands_sent));
    add("commands_completed", std::to_string(s.commands_completed));
    add("commands_failed", std::to_string(s.commands_failed));
    add("connections", std::to_string(s.connections));
    add("faults", std::to_string(s.faults));
    add("last_error", s.last_error);
    statusPub_->publish(m);
}

void RobotBridgeNode::publishOdometry(const MotionFrame &m)
{
    // robot heading: since robot boot, clockwise -> ROS counter-clockwise
    const double robotYaw = -static_cast<double>(m.heading);
    const uint64_t timeUs = m.velocity_time_us;

    if (!haveMotion_)
    {
        yawOffset_ = -robotYaw;
        haveMotion_ = true;
        lastMotionTimeUs_ = timeUs;
        lastYaw_ = 0.0;
    }
    else if (timeUs < lastMotionTimeUs_)
    {
        RCLCPP_WARN(get_logger(), "robot time went back (reboot?) - odometry continues from the last pose");
        yawOffset_ = lastYaw_ - robotYaw;
        lastMotionTimeUs_ = timeUs;
    }
    const double yaw = robotYaw + yawOffset_;

    const double dt = static_cast<double>(timeUs - lastMotionTimeUs_) * 1e-6;
    double yawRate = 0.0;
    if (dt > 0.0)
    {
        x_ += m.velocity * std::cos(yaw) * dt;
        y_ += m.velocity * std::sin(yaw) * dt;
        yawRate = (yaw - lastYaw_) / dt;
    }
    lastMotionTimeUs_ = timeUs;
    lastYaw_ = yaw;

    nav_msgs::msg::Odometry o;
    o.header.stamp = now();
    o.header.frame_id = odomFrame_;
    o.child_frame_id = baseFrame_;
    o.pose.pose.position.x = x_;
    o.pose.pose.position.y = y_;
    o.pose.pose.orientation.z = std::sin(yaw / 2.0);
    o.pose.pose.orientation.w = std::cos(yaw / 2.0);
    o.twist.twist.linear.x = m.velocity;
    o.twist.twist.angular.z = yawRate;
    odomPub_->publish(o);

    // slam_toolbox reads the odometry from TF odom -> base_link, not from the /odom topic
    if (publishTf_)
    {
        geometry_msgs::msg::TransformStamped t;
        t.header = o.header;
        t.child_frame_id = baseFrame_;
        t.transform.translation.x = x_;
        t.transform.translation.y = y_;
        t.transform.rotation = o.pose.pose.orientation;
        tf_->sendTransform(t);
    }

    publishModelInputs(o, yaw);
}

void RobotBridgeNode::publishModelInputs(const nav_msgs::msg::Odometry &o, double yaw)
{
    // all stamped with o.header.stamp: the time the PC received the robot's estimate

    // linear.x [m/s] along the direction of travel (negative = backward), angular.z [rad/s] counter-clockwise
    geometry_msgs::msg::TwistStamped v;
    v.header.stamp = o.header.stamp;
    v.header.frame_id = baseFrame_;
    v.twist = o.twist.twist;
    velocityPub_->publish(v);

    // heading since the bridge got the first estimate (= odom yaw), rotation about z in odom, counter-clockwise: yaw = 2 * atan2(z, w) in -pi..pi
    const double wrapped = std::atan2(std::sin(yaw), std::cos(yaw));  // w >= 0, so the formula stays in -pi..pi
    geometry_msgs::msg::QuaternionStamped h;
    h.header.stamp = o.header.stamp;
    h.header.frame_id = odomFrame_;
    h.quaternion.z = std::sin(wrapped / 2.0);
    h.quaternion.w = std::cos(wrapped / 2.0);
    headingPub_->publish(h);

    // Pose on the SLAM map: latest TF map -> odom (slam_toolbox, ~ scan rate) * current odometry.
    // Not a lookup map -> base_link: that returns the last common time, i.e. lags behind at the SLAM rate.
    geometry_msgs::msg::TransformStamped t;
    try
    {
        t = tfBuffer_->lookupTransform(mapFrame_, odomFrame_, tf2::TimePointZero);
    }
    catch (const tf2::TransformException &e)
    {
        if (haveMapPose_)
            RCLCPP_WARN(get_logger(), "no robot pose on the map (is slam_toolbox running?): %s", e.what());
        haveMapPose_ = false;
        return;
    }
    if (!haveMapPose_)
        RCLCPP_INFO(get_logger(), "robot pose on the map available, publishing ~/pose");
    haveMapPose_ = true;

    const auto &q = t.transform.rotation;
    const double mapYaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double c = std::cos(mapYaw), s = std::sin(mapYaw);
    const double robotYaw = mapYaw + yaw;

    geometry_msgs::msg::PoseStamped p;
    p.header.stamp = o.header.stamp;  // time of the odometry sample
    p.header.frame_id = mapFrame_;
    p.pose.position.x = t.transform.translation.x + c * x_ - s * y_;
    p.pose.position.y = t.transform.translation.y + s * x_ + c * y_;
    p.pose.orientation.z = std::sin(robotYaw / 2.0);
    p.pose.orientation.w = std::cos(robotYaw / 2.0);
    posePub_->publish(p);
}

// Where the LD06 sits on the robot. laser_yaw turns the scan if the lidar's 0 deg does not point forward.
void RobotBridgeNode::publishLaserMount()
{
    const double x = declare_parameter<double>("laser_x", 0.0);
    const double y = declare_parameter<double>("laser_y", 0.0);
    const double z = declare_parameter<double>("laser_z", 0.1);
    const double yaw = declare_parameter<double>("laser_yaw", 0.0);
    if (!publishTf_)
        return;
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = baseFrame_;
    t.child_frame_id = lidarFrame_;
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.translation.z = z;
    t.transform.rotation.z = std::sin(yaw / 2.0);
    t.transform.rotation.w = std::cos(yaw / 2.0);
    staticTf_->sendTransform(t);
}

// LD06 measures clockwise, LaserScan is counter-clockwise.
void RobotBridgeNode::addLidarFrame(const LiData &f)
{
    if (f.startAngle < lastStart_ && points_ > 50)
    {
        scan_.header.stamp = now();
        scan_.header.frame_id = lidarFrame_;
        scan_.angle_min = 0.0F;
        scan_.angle_increment = static_cast<float>(M_PI / 180.0);
        scan_.angle_max = scan_.angle_increment * 359.0F;
        scan_.scan_time = f.speed > 0 ? 360.0F / f.speed : 0.1F;
        scan_.time_increment = scan_.scan_time / 360.0F;
        scan_.range_min = 0.02F;
        scan_.range_max = 12.0F;
        scanPub_->publish(scan_);
    }
    if (f.startAngle < lastStart_ || scan_.ranges.empty())
    {
        scan_.ranges.assign(360, std::numeric_limits<float>::quiet_NaN());
        scan_.intensities.assign(360, 0.0F);
        points_ = 0;
    }
    lastStart_ = f.startAngle;

    const int span = (f.endAngle - f.startAngle + 36000) % 36000;  // 0.01 deg
    for (int i = 0; i < POINT_PER_PACK; ++i)
    {
        const float range = f.point[i].distanceValue / 1000.0F;
        if (range < 0.02F || range > 12.0F)
            continue;
        const double angle = (f.startAngle + span * i / 11.0) / 100.0;
        // a frame crossing 0 deg has angles above 360: wrap into 0..359 (% alone can give a negative bin)
        const int bin = (static_cast<int>(std::lround(360.0 - angle)) % 360 + 360) % 360;
        if (std::isnan(scan_.ranges[bin]) || range < scan_.ranges[bin])
        {
            scan_.ranges[bin] = range;
            scan_.intensities[bin] = f.point[i].confidence;
        }
        ++points_;
    }
}

}  // namespace robot_bridge

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<robot_bridge::RobotBridgeNode>());
    rclcpp::shutdown();
    return 0;
}
