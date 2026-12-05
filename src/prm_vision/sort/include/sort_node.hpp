#include <iostream>
#include <fstream>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <memory>
#include <geometry_msgs/msg/point.hpp>
#include "vision_msgs/msg/key_points.hpp"
#include "vision_msgs/msg/predicted_armor.hpp"
#include "vision_msgs/msg/target.hpp"
#include "tracker_3d.hpp"

class SortNode : public rclcpp::Node {
    public:
        SortNode();
        void armorPositionCallback(const vision_msgs::msg::PredictedArmor::SharedPtr msg);
        void keyPointsCallback(const vision_msgs::msg::KeyPoints::SharedPtr msg);
        void processDetections(const std::vector<geometry_msgs::msg::Point> & detections, const rclcpp::Time & stamp, std_msgs::msg::Header header);
    private:
        rclcpp::Subscription<vision_msgs::msg::PredictedArmor>::SharedPtr armor_position_subscriber;
        rclcpp::Subscription<vision_msgs::msg::KeyPoints>::SharedPtr key_points_subscriber;
        rclcpp::Publisher<vision_msgs::msg::Target>::SharedPtr positions_plus_labels_publisher;

        rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
        std::vector<KalmanTracker3D> trackers_;
};