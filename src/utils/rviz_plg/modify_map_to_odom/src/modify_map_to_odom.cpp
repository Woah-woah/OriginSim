#include "modify_map_to_odom/modify_map_to_odom.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2/LinearMath/Quaternion.h>

namespace modify_map_to_odom
{
ModifyMapToOdom::ModifyMapToOdom(const rclcpp::NodeOptions & options)
: Node("modify_map_to_odom", options)
{
  parent_frame_ = declare_parameter<std::string>("parent_frame", "map");
  target_frame_ = declare_parameter<std::string>("target_frame", "odom");
  x_ = declare_parameter<double>("X", 0.0);
  y_ = declare_parameter<double>("Y", 0.0);
  yaw_ = declare_parameter<double>("Rotation", 0.0);

  if (parent_frame_.empty() || target_frame_.empty() || parent_frame_ == target_frame_) {
    throw std::invalid_argument("parent_frame and target_frame must be nonempty and distinct");
  }
  if (!std::isfinite(x_) || !std::isfinite(y_) || !std::isfinite(yaw_)) {
    throw std::invalid_argument("X, Y and Rotation must be finite");
  }

  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);

  // 增量只作用于当前会话；使用易失话题，重启后不会重放旧操作。
  // 订阅与定时器共用默认互斥回调组，保证位姿更新和发布不会并发。
  shift_subscription_ = create_subscription<geometry_msgs::msg::Vector3>(
    "map_to_odom_shift", rclcpp::QoS(10).reliable().durability_volatile(),
    [this](const geometry_msgs::msg::Vector3 & shift) {applyShift(shift);});
  publish_timer_ = create_wall_timer(
    std::chrono::milliseconds(10), std::bind(&ModifyMapToOdom::publishTransform, this));

  RCLCPP_INFO(
    get_logger(), "Publishing %s -> %s; manual shifts on %s (dx, dy in m, dyaw in rad)",
    parent_frame_.c_str(), target_frame_.c_str(), shift_subscription_->get_topic_name());
}

void ModifyMapToOdom::applyShift(const geometry_msgs::msg::Vector3 & shift)
{
  const double next_x = x_ + shift.x;
  const double next_y = y_ + shift.y;
  const double next_yaw = yaw_ + shift.z;

  if (!std::isfinite(next_x) || !std::isfinite(next_y) || !std::isfinite(next_yaw)) {
    RCLCPP_WARN(get_logger(), "Ignoring non-finite map_to_odom_shift or overflowing result");
    return;
  }

  // X/Y 沿父坐标系平移，z 分量表示平面偏航角增量。
  x_ = next_x;
  y_ = next_y;
  yaw_ = std::atan2(std::sin(next_yaw), std::cos(next_yaw));
}

void ModifyMapToOdom::publishTransform()
{
  const auto stamp = now();
  // 仿真尚未收到 /clock 时不发布零时间戳 TF。
  if (stamp.nanoseconds() == 0) {
    return;
  }

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = stamp;
  transform.header.frame_id = parent_frame_;
  transform.child_frame_id = target_frame_;
  transform.transform.translation.x = x_;
  transform.transform.translation.y = y_;

  tf2::Quaternion rotation;
  rotation.setRPY(0.0, 0.0, yaw_);
  transform.transform.rotation.x = rotation.x();
  transform.transform.rotation.y = rotation.y();
  transform.transform.rotation.z = rotation.z();
  transform.transform.rotation.w = rotation.w();
  broadcaster_->sendTransform(transform);
}
}  // namespace modify_map_to_odom

RCLCPP_COMPONENTS_REGISTER_NODE(modify_map_to_odom::ModifyMapToOdom)
