// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_
#define ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// STD
#include <memory>
#include <string>
#include <vector>

#include "kalman_filter.hpp"
#include "tracker.hpp"
#include "vision_msgs/msg/key_points.hpp"
#include "vision_msgs/msg/predicted_armor.hpp"
#include "vision_msgs/msg/target.hpp"


namespace rm_auto_aim
{
class ArmorProcessorNode : public rclcpp::Node
{
public:
  explicit ArmorProcessorNode();

private:
  void armorsCallback(const vision_msgs::msg::PredictedArmor::SharedPtr armors_ptr);

  void publishMarkers(vision_msgs::msg::Target target_msg);

  // Last time received msg
  rclcpp::Time last_time_;

  // Initial KF matrices
  KalmanFilterMatrices kf_matrices_;
  double dt_;

  // Armor tracker
  std::unique_ptr<Tracker> tracker_;

  rclcpp::Subscription<vision_msgs::msg::PredictedArmor>::SharedPtr armors_sub_;

  // Publisher
  rclcpp::Publisher<vision_msgs::msg::Target>::SharedPtr target_pub_;

  // Visualization marker publisher
  visualization_msgs::msg::Marker position_marker_;
  visualization_msgs::msg::Marker velocity_marker_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  // Debug information publishers
  bool debug_;
  std::shared_ptr<rclcpp::ParameterEventHandler> debug_param_sub_;
  std::shared_ptr<rclcpp::ParameterCallbackHandle> debug_cb_handle_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_PROCESSOR__PROCESSOR_NODE_HPP_