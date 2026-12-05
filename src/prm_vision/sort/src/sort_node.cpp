#include "sort_node.hpp"
#include "Hungarian.h"
#include <cmath>
#include <set>
#include <algorithm>

constexpr double MM_TO_M = 0.001;

SortNode::SortNode() : Node("sort_node") {
  armor_position_subscriber = this->create_subscription<vision_msgs::msg::PredictedArmor>(
      "predicted_armor", rclcpp::SensorDataQoS(),
      std::bind(&SortNode::armorPositionCallback, this, std::placeholders::_1));
  key_points_subscriber = this->create_subscription<vision_msgs::msg::KeyPoints>(
      "key_points", rclcpp::SensorDataQoS(),
      std::bind(&SortNode::keyPointsCallback, this, std::placeholders::_1));
  positions_plus_labels_publisher =
      this->create_publisher<vision_msgs::msg::Target>("predicted_armor_labels", 10);
  RCLCPP_INFO(this->get_logger(), "SORT 3D tracker initialized.");
}

double euclideanDist3D(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
  return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}

void SortNode::processDetections(
    const std::vector<geometry_msgs::msg::Point> &detections,
    const rclcpp::Time &stamp, std_msgs::msg::Header header) {
    // ---------------- PARAMETERS ----------------
    // Minimum association distance in meters.
    const double base_match_dist = 0.1;
    // Additional allowance for elapsed time.
    const double speed_allowance = 2.0;
    // Maximum time a tracker survives without a detection.
    const double max_age_seconds = 0.5;
    // Number of consecutive detections needed for confirmation.
    const int min_hits = 2;
    // --------------------------------------------

    // Calculate actual measurement time difference.
    double dt = 0.033;
    if (last_time_.nanoseconds() != 0) {
        dt = (stamp - last_time_).seconds();
    }
    if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0) {
        dt = 0.033;
    }
    last_time_ = stamp;

    // Time-aware association threshold.
    const double max_match_dist = base_match_dist + speed_allowance * dt;
    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Detections: %zu | Trackers: %zu | dt: %.4f | Gate: %.3f m",
        detections.size(), trackers_.size(), dt, max_match_dist);

    // 1. Predict existing trackers.
    std::vector<geometry_msgs::msg::Point> predictions;
    predictions.reserve(trackers_.size());
    for (auto &trk : trackers_) {
        predictions.push_back(trk.predict(dt));
    }

    // 2. Build cost matrix.
    const size_t trk_num = predictions.size();
    const size_t det_num = detections.size();
    std::vector<std::vector<double>> cost_matrix(trk_num, std::vector<double>(det_num, 0.0));
    for (size_t i = 0; i < trk_num; ++i) {
        for (size_t j = 0; j < det_num; ++j) {
            cost_matrix[i][j] = euclideanDist3D(predictions[i], detections[j]);
        }
    }

    // 3. Hungarian assignment.
    std::vector<int> assignment;
    if (trk_num > 0 && det_num > 0) {
        HungarianAlgorithm hungarian;
        hungarian.Solve(cost_matrix, assignment);
    }

    // 4. Apply valid assignments.
    std::set<int> matched_dets;
    for (size_t i = 0; i < assignment.size() && i < trk_num; ++i) {
        const int det_idx = assignment[i];
        if (det_idx < 0 || static_cast<size_t>(det_idx) >= det_num) {
            continue;
        }
        const double distance = cost_matrix[i][det_idx];
        RCLCPP_INFO_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Tracker %d -> Detection %d | Distance: %.3f m",
            trackers_[i].id, det_idx, distance);
        if (distance <= max_match_dist) {
            trackers_[i].update(detections[det_idx]);
            matched_dets.insert(det_idx);
        }
    }

    // 5. Create trackers for unmatched detections.
    for (size_t j = 0; j < det_num; ++j) {
        if (matched_dets.find(static_cast<int>(j)) == matched_dets.end()) {
            trackers_.emplace_back(detections[j]);
            RCLCPP_WARN(
                this->get_logger(),
                "Created tracker ID %d at (%.3f, %.3f, %.3f)",
                trackers_.back().id, detections[j].x, detections[j].y, detections[j].z);
        }
    }

    // 6. Publish confirmed tracks and remove expired trackers.
    for (auto it = trackers_.begin(); it != trackers_.end();) {
        if (it->time_since_update == 0.0 && it->hit_streak >= min_hits) {
            const cv::Mat state = it->getState();
            vision_msgs::msg::Target target;
            target.id = it->id;
            target.tracking = true;
            target.suggest_fire = false;
            target.header = header;
            target.x = state.at<float>(0);
            target.y = state.at<float>(1);
            target.z = state.at<float>(2);
            target.pitch = 0.0;
            target.yaw = 0.0;
            target.roll = 0.0;
            target.x_vel = state.at<float>(3);
            target.y_vel = state.at<float>(4);
            target.z_vel = state.at<float>(5);
            positions_plus_labels_publisher->publish(target);
        }
        // Remove tracks based on elapsed time, not frame count.
        if (it->time_since_update > max_age_seconds) {
            RCLCPP_WARN(this->get_logger(), "Removing expired tracker ID %d", it->id);
            it = trackers_.erase(it);
        } else {
            ++it;
        }
    }
}

void SortNode::armorPositionCallback(const vision_msgs::msg::PredictedArmor::SharedPtr msg) {

    // Validate measurement.
    if (!std::isfinite(msg->x) || !std::isfinite(msg->y) || !std::isfinite(msg->z)) {
        RCLCPP_WARN(this->get_logger(), "Ignoring invalid armor measurement.");
        return;
    }

    const double range = std::hypot(msg->x, msg->y, msg->z);

    if (range < 1e-6) {
        RCLCPP_WARN(
            this->get_logger(),
            "Ignoring zero-position armor measurement."
        );
        return;
    }

    RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Armor measurement: X=%.3f Y=%.3f Z=%.3f Range=%.3f m",
        msg->x, msg->y, msg->z, range);

    geometry_msgs::msg::Point p;
    p.x = msg->x * MM_TO_M;
    p.y = msg->y * MM_TO_M;
    p.z = msg->z * MM_TO_M;
    std::vector<geometry_msgs::msg::Point> detections{p};

    // Use estimator measurement timestamp, not callback arrival time.
    rclcpp::Time stamp(msg->header.stamp, this->get_clock()->get_clock_type());
    // Fall back to node time if estimator timestamp is zero.
    if (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0) {
        stamp = this->now();
    }

    processDetections(detections, stamp, msg->header);
}

void SortNode::keyPointsCallback(const vision_msgs::msg::KeyPoints::SharedPtr msg) {}

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SortNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
