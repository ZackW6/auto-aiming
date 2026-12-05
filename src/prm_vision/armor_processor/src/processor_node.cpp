// Copyright 2022 Chen Jun

#include "processor_node.hpp"

// STD
#include <memory>
#include <vector>

namespace rm_auto_aim
{
ArmorProcessorNode::ArmorProcessorNode()
: Node("armor_processor"), last_time_(0), dt_(0.0)
{
    RCLCPP_INFO(this->get_logger(), "Starting ProcessorNode!");

    // Kalman Filter initial matrix
    // A - state transition matrix
    // clang-format off
    Eigen::Matrix<double, 6, 6> f;
    f <<  1,  0,  0, dt_, 0,  0,
            0,  1,  0,  0, dt_, 0,
            0,  0,  1,  0,  0, dt_,
            0,  0,  0,  1,  0,  0,
            0,  0,  0,  0,  1,  0,
            0,  0,  0,  0,  0,  1;
    // clang-format on

    // H - measurement matrix
    Eigen::Matrix<double, 3, 6> h;
    h.setIdentity();

    // Q - process noise covariance matrix
    Eigen::DiagonalMatrix<double, 6> q;
    q.diagonal() << 0.01, 0.01, 0.01, 0.1, 0.1, 0.1;

    // R - measurement noise covariance matrix
    Eigen::DiagonalMatrix<double, 3> r;
    r.diagonal() << 0.05, 0.05, 0.05;

    // P - error estimate covariance matrix
    Eigen::DiagonalMatrix<double, 6> p;
    p.setIdentity();

    kf_matrices_ = KalmanFilterMatrices{f, h, q, r, p};

    // Tracker
    double max_match_distance = this->declare_parameter("tracker.max_match_distance", 0.2);
    int tracking_threshold = this->declare_parameter("tracker.tracking_threshold", 5);
    int lost_threshold = this->declare_parameter("tracker.lost_threshold", 5);
    tracker_ =
        std::make_unique<Tracker>(kf_matrices_, max_match_distance, tracking_threshold, lost_threshold);


    armors_sub_ = this->create_subscription<vision_msgs::msg::PredictedArmor>(
        "predicted_armor", 1, std::bind(&ArmorProcessorNode::armorsCallback, this, std::placeholders::_1));

    // Publisher
    target_pub_ = this->create_publisher<vision_msgs::msg::Target>("predicted_armor_labels", 10);

    // Visualization Marker Publisher
    // See http://wiki.ros.org/rviz/DisplayTypes/Marker
    position_marker_.ns = "position";
    position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
    position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
    position_marker_.color.a = 1.0;
    position_marker_.color.g = 1.0;
    velocity_marker_.type = visualization_msgs::msg::Marker::ARROW;
    position_marker_.ns = "velocity";
    velocity_marker_.scale.x = 0.03;
    velocity_marker_.scale.y = 0.05;
    velocity_marker_.color.a = 1.0;
    velocity_marker_.color.b = 1.0;
    marker_pub_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("/processor/marker", 10);

    // Debug Publishers
    debug_ = this->declare_parameter("debug", true);
    // if (debug_) {
    // }

    debug_param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    debug_cb_handle_ =
    debug_param_sub_->add_parameter_callback("debug", [this](const rclcpp::Parameter & p) {
        debug_ = p.as_bool();
        // debug_ ? createDebugPublishers() : destroyDebugPublishers();
    });
}

void ArmorProcessorNode::armorsCallback(
  const vision_msgs::msg::PredictedArmor::SharedPtr armors_msg)
{
    vision_msgs::msg::Target target_msg;
    //   rclcpp::Time time = armors_msg->header.stamp;
    // target_msg.header.stamp = time;
    // target_msg.header.frame_id = target_frame_;

    if (tracker_->tracker_state == Tracker::LOST) {
        tracker_->init(armors_msg);
        target_msg.tracking = false;
    } else {
        // Set dt
        // You guys don't save time yet
        dt_ = .02; //(time - last_time_).seconds();
        // Update state
        tracker_->update(armors_msg, dt_);

        if (tracker_->tracker_state == Tracker::DETECTING) {
        target_msg.tracking = false;
        } else if (
        tracker_->tracker_state == Tracker::TRACKING ||
        tracker_->tracker_state == Tracker::TEMP_LOST) {
        target_msg.tracking = true;
        target_msg.id = tracker_->tracking_id;
        }
    }

    if (target_msg.tracking) {
        target_msg.x = tracker_->target_state(0);
        target_msg.y = tracker_->target_state(1);
        target_msg.z = tracker_->target_state(2);
        target_msg.x_vel = tracker_->target_state(3);
        target_msg.y_vel = tracker_->target_state(4);
        target_msg.z_vel = tracker_->target_state(5);
    }

    target_pub_->publish(target_msg);

    publishMarkers(target_msg);

    //TODO don't get time yet
    // last_time_ = time;

    if (debug_) {
        RCLCPP_INFO_STREAM(this->get_logger(), "Tracker state:" << tracker_->tracker_state);
    }
    }

    void ArmorProcessorNode::publishMarkers(vision_msgs::msg::Target target_msg)
    {
    position_marker_.header = target_msg.header;
    velocity_marker_.header = target_msg.header;

    if (target_msg.tracking) {
        position_marker_.action = visualization_msgs::msg::Marker::ADD;
        position_marker_.pose.position.x = target_msg.x;
        position_marker_.pose.position.y = target_msg.y;
        position_marker_.pose.position.z = target_msg.z;
        position_marker_.color.r = target_msg.suggest_fire ? 0. : 1.;

        velocity_marker_.action = visualization_msgs::msg::Marker::ADD;
        velocity_marker_.points.clear();
        geometry_msgs::msg::Point arrow_start = geometry_msgs::msg::Point();
        arrow_start.x = target_msg.x;
        arrow_start.y = target_msg.y;
        arrow_start.z = target_msg.z;
        velocity_marker_.points.emplace_back(arrow_start);
        geometry_msgs::msg::Point arrow_end = geometry_msgs::msg::Point();
        arrow_end.x = target_msg.x;
        arrow_end.y = target_msg.y;
        arrow_end.z = target_msg.z;
        arrow_end.x += target_msg.x_vel;
        arrow_end.y += target_msg.y_vel;
        arrow_end.z += target_msg.z_vel;
        velocity_marker_.points.emplace_back(arrow_end);
    } else {
        position_marker_.action = visualization_msgs::msg::Marker::DELETE;
        velocity_marker_.action = visualization_msgs::msg::Marker::DELETE;
    }

    visualization_msgs::msg::MarkerArray marker_array;
    marker_array.markers.emplace_back(position_marker_);
    marker_array.markers.emplace_back(velocity_marker_);
    marker_pub_->publish(marker_array);
}

}  // namespace rm_auto_aim

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rm_auto_aim::ArmorProcessorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}