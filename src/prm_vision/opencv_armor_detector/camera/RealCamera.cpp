#include <opencv2/opencv.hpp>
#include "CameraIO.h"

class RealCamera : CameraIO {
    public: 
        cv::Mat getFrame(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg) override {
            return cv_bridge::toCvShare(image_msg, "bgr8")->image;
        }
    private: 
};