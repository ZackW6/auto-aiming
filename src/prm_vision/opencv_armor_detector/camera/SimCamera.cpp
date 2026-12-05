#include <opencv2/opencv.hpp>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/msg/image.hpp>

class CameraIO {
    public: 
        virtual cv::Mat getFrame() = 0;
    private: 
};