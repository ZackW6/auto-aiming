
#ifndef TRACKER_3D_HPP
#define TRACKER_3D_HPP

#include <opencv2/video/tracking.hpp>
#include <geometry_msgs/msg/point.hpp>

#include <cmath>

class KalmanTracker3D {
public:
    static inline int kf_count = 0;

    int id;
    double time_since_update = 0.0;  // Seconds since last detection
    int hits = 1;
    int hit_streak = 1;

    explicit KalmanTracker3D(const geometry_msgs::msg::Point &init_pt) {
        id = kf_count++;

        // State: [x, y, z, vx, vy, vz]
        // Measurement: [x, y, z]
        kf_.init(6, 3, 0, CV_32F);

        kf_.transitionMatrix = cv::Mat::eye(6, 6, CV_32F);

        kf_.measurementMatrix = cv::Mat::zeros(3, 6, CV_32F);

        for (int i = 0; i < 3; ++i) {
            kf_.measurementMatrix.at<float>(i, i) = 1.0f;
        }

        // Measurement noise covariance.
        // Initial assumption: approximately 10 cm standard deviation.
        cv::setIdentity(
            kf_.measurementNoiseCov,
            cv::Scalar::all(0.01)
        );

        // Initialize state.
        kf_.statePost = cv::Mat::zeros(6, 1, CV_32F);

        kf_.statePost.at<float>(0) = static_cast<float>(init_pt.x);
        kf_.statePost.at<float>(1) = static_cast<float>(init_pt.y);
        kf_.statePost.at<float>(2) = static_cast<float>(init_pt.z);

        // Position and velocity uncertainty.
        kf_.errorCovPost = cv::Mat::zeros(6, 6, CV_32F);

        for (int i = 0; i < 3; ++i) {
            kf_.errorCovPost.at<float>(i, i) = 0.1f;
            kf_.errorCovPost.at<float>(i + 3, i + 3) = 4.0f;
        }

        updateProcessNoise(0.033);
    }

    geometry_msgs::msg::Point predict(double dt) {
        if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0) {
            dt = 0.033;
        }

        const float fdt = static_cast<float>(dt);

        // Constant-velocity model.
        kf_.transitionMatrix = cv::Mat::eye(6, 6, CV_32F);

        kf_.transitionMatrix.at<float>(0, 3) = fdt;
        kf_.transitionMatrix.at<float>(1, 4) = fdt;
        kf_.transitionMatrix.at<float>(2, 5) = fdt;

        updateProcessNoise(dt);

        cv::Mat pred = kf_.predict();

        // A missed detection breaks consecutive confirmation.
        if (time_since_update > 0.0) {
            hit_streak = 0;
        }

        time_since_update += dt;

        geometry_msgs::msg::Point pt;

        pt.x = pred.at<float>(0);
        pt.y = pred.at<float>(1);
        pt.z = pred.at<float>(2);

        return pt;
    }

    void update(const geometry_msgs::msg::Point &meas_pt) {
        time_since_update = 0.0;

        hits++;
        hit_streak++;

        cv::Mat measurement = (cv::Mat_<float>(3, 1) <<
            static_cast<float>(meas_pt.x),
            static_cast<float>(meas_pt.y),
            static_cast<float>(meas_pt.z)
        );

        kf_.correct(measurement);
    }

    cv::Mat getState() const {
        return kf_.statePost.clone();
    }

private:
    cv::KalmanFilter kf_;

    // Continuous white-acceleration process noise model.
    void updateProcessNoise(double dt) {
        const float q = 1.0f;

        const float dt2 = static_cast<float>(dt * dt);
        const float dt3 = dt2 * static_cast<float>(dt);
        const float dt4 = dt2 * dt2;

        kf_.processNoiseCov = cv::Mat::zeros(6, 6, CV_32F);

        for (int axis = 0; axis < 3; ++axis) {
            kf_.processNoiseCov.at<float>(axis, axis) =
                q * dt4 / 4.0f;

            kf_.processNoiseCov.at<float>(axis, axis + 3) =
                q * dt3 / 2.0f;

            kf_.processNoiseCov.at<float>(axis + 3, axis) =
                q * dt3 / 2.0f;

            kf_.processNoiseCov.at<float>(axis + 3, axis + 3) =
                q * dt2;
        }
    }
};

#endif
