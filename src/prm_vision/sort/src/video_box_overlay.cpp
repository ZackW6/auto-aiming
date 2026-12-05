#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <vision_msgs/msg/target.hpp>
#include <mutex>
#include <chrono>

class VideoBoxOverlayNode : public rclcpp::Node {
public:
  VideoBoxOverlayNode()
  : Node("video_box_overlay_node"),
    last_armor_time_(0, 0, this->get_clock()->get_clock_type())
  {
    // Match topic published by SortNode ("predicted_armor_labels")
    // Using SensorDataQoS() ensures it connects whether SortNode uses BestEffort or Reliable
    armor_sub_ = this->create_subscription<vision_msgs::msg::Target>(
      "predicted_armor_labels", rclcpp::SensorDataQoS(),
      std::bind(&VideoBoxOverlayNode::armorCallback, this, std::placeholders::_1));

    debug_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>("sort_debug_image", 10);

    render_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(33),
      std::bind(&VideoBoxOverlayNode::renderCallback, this));

    RCLCPP_INFO(this->get_logger(), "VideoBoxOverlayNode started. Listening on: %s",
                armor_sub_->get_topic_name());
  }

private:
  void armorCallback(const vision_msgs::msg::Target::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(data_mutex_);
    latest_armor_ = msg;
    last_armor_time_ = this->now();
    msg_count_++;

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
      "Received Target #%zu | ID: %d | x: %.3f, y: %.3f, z: %.3f",
      msg_count_, msg->id, msg->x, msg->y, msg->z);
  }

  void renderCallback() {
    const int width = 800;
    const int height = 800;
    const int cx = width / 2;
    const int cy = height / 2;
    const double pixels_per_meter = 500.0;

    cv::Mat frame = cv::Mat::zeros(height, width, CV_8UC3);

    // Draw 1-meter grid lines and center crosshairs
    int step = static_cast<int>(pixels_per_meter);
    for (int x = cx % step; x < width; x += step) {
      cv::line(frame, cv::Point(x, 0), cv::Point(x, height), cv::Scalar(35, 35, 35), 1);
    }
    for (int y = cy % step; y < height; y += step) {
      cv::line(frame, cv::Point(0, y), cv::Point(width, y), cv::Scalar(35, 35, 35), 1);
    }
    cv::line(frame, cv::Point(cx, 0), cv::Point(cx, height), cv::Scalar(80, 80, 80), 1);
    cv::line(frame, cv::Point(0, cy), cv::Point(width, cy), cv::Scalar(80, 80, 80), 1);
    cv::putText(frame, "(0,0)", cv::Point(cx + 5, cy - 5),
                cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(120, 120, 120), 1);

    vision_msgs::msg::Target::SharedPtr armor;
    rclcpp::Time armor_time(0, 0, this->get_clock()->get_clock_type());
    size_t count = 0;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      armor = latest_armor_;
      armor_time = last_armor_time_;
      count = msg_count_;
    }

    // Warn every 2 seconds if nothing has arrived yet
    if (!armor) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Waiting for messages on '%s' (publishers connected: %zu)...",
        armor_sub_->get_topic_name(), armor_sub_->get_publisher_count());

      cv::putText(frame, "STATUS: Waiting for SortNode messages...", cv::Point(20, 30),
                  cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 165, 255), 2);
    } else {
      double age = (this->now() - armor_time).seconds();

      // Always draw HUD status at top-left
      std::string hud = cv::format("Msgs: %zu | Age: %.2fs | Pos: (%.2f, %.2f, %.2f)",
                                   count, age, armor->x, armor->y, armor->z);
      cv::putText(frame, hud, cv::Point(20, 30),
                  cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 0), 1);

      int u = cx + static_cast<int>(armor->x * pixels_per_meter);
      int v = cy - static_cast<int>(armor->y * pixels_per_meter);

      // Alert if coordinates fall outside the 800x800 canvas (+/- 4.0 meters)
      if (u < 0 || u >= width || v < 0 || v >= height) {
        cv::putText(frame, "WARNING: Target off-screen! Adjust pixels_per_meter.",
                    cv::Point(20, 60), cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 0, 255), 2);
      }

      // Draw green if fresh (< 0.5s), gray if stale
      cv::Scalar box_color = (age < 0.5) ? cv::Scalar(0, 255, 0) : cv::Scalar(120, 120, 120);
      int box_w = 40;
      int box_h = 40;

      cv::Rect box(u - box_w / 2, v - box_h / 2, box_w, box_h);
      cv::rectangle(frame, box, box_color, 2);
      cv::circle(frame, cv::Point(u, v), 4, cv::Scalar(0, 0, 255), -1);

      std::string label = "ID: " + std::to_string(armor->id) +
                          " (" + cv::format("%.2f", armor->x) + ", " + cv::format("%.2f", armor->y) + ")";
      cv::putText(frame, label, cv::Point(box.x, std::max(15, box.y - 8)),
                  cv::FONT_HERSHEY_SIMPLEX, 0.5, box_color, 1);
    }

    std_msgs::msg::Header header;
    header.stamp = this->now();
    header.frame_id = "map";
    auto out_msg = cv_bridge::CvImage(header, "bgr8", frame).toImageMsg();
    debug_img_pub_->publish(*out_msg);

    cv::imshow("SORT 2D Top-Down View", frame);
    cv::waitKey(1);
  }

  rclcpp::Subscription<vision_msgs::msg::Target>::SharedPtr armor_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_img_pub_;
  rclcpp::TimerBase::SharedPtr render_timer_;

  std::mutex data_mutex_;
  vision_msgs::msg::Target::SharedPtr latest_armor_;
  rclcpp::Time last_armor_time_;
  size_t msg_count_ = 0;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VideoBoxOverlayNode>());
  cv::destroyAllWindows();
  rclcpp::shutdown();
  return 0;
}
