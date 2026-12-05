#include <opencv2/opencv.hpp>
#include "cv_bridge/cv_bridge.h"

class CameraIO {
    public: 
        virtual cv::Mat getFrame(const sensor_msgs::msg::Image::ConstSharedPtr &image_msg) = 0;
    private: 
};