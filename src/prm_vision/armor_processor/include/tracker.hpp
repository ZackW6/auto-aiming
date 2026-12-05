// Copyright 2022 Chen Jun

#ifndef ARMOR_PROCESSOR__TRACKER_HPP_
#define ARMOR_PROCESSOR__TRACKER_HPP_

// Eigen
#include <Eigen/Eigen>

// ROS
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>

#include "kalman_filter.hpp"
// STD
#include <memory>

#include "vision_msgs/msg/key_points.hpp"
#include "vision_msgs/msg/predicted_armor.hpp"
#include "vision_msgs/msg/target.hpp"


namespace rm_auto_aim
{
class Tracker
{
public:
  Tracker(
    const KalmanFilterMatrices & kf_matrices, double max_match_distance, int tracking_threshold,
    int lost_threshold);

  void init(const vision_msgs::msg::PredictedArmor::SharedPtr & armors_msg);

  void update(const vision_msgs::msg::PredictedArmor::SharedPtr & armors_msg, const double & dt);

  enum State {
    LOST,
    DETECTING,
    TRACKING,
    TEMP_LOST,
  } tracker_state;

  char tracking_id;
  Eigen::VectorXd target_state;

private:
  KalmanFilterMatrices kf_matrices_;
  std::unique_ptr<KalmanFilter> kf_;

  Eigen::Vector3d tracking_velocity_;

  double max_match_distance_;

  int tracking_threshold_;
  int lost_threshold_;

  int detect_count_;
  int lost_count_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_PROCESSOR__TRACKER_HPP_