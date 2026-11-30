#ifndef MODIFY_MAP_TO_ODOM__MODIFY_MAP_TO_ODOM_HPP
#define MODIFY_MAP_TO_ODOM__MODIFY_MAP_TO_ODOM_HPP

#include <memory>
#include <string>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace modify_map_to_odom
{
class ModifyMapToOdom : public rclcpp::Node
{
public:
  explicit ModifyMapToOdom(const rclcpp::NodeOptions & options);

private:
  void applyShift(const geometry_msgs::msg::Vector3 & shift);
  void publishTransform();

  std::string parent_frame_;
  std::string target_frame_;
  double x_;
  double y_;
  double yaw_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr shift_subscription_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};
}  // namespace modify_map_to_odom

#endif  // MODIFY_MAP_TO_ODOM__MODIFY_MAP_TO_ODOM_HPP
