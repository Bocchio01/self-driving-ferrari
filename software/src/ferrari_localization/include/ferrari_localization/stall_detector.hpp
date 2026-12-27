#pragma once

#include <deque>
#include <vector>

#include <Eigen/Dense>

namespace ferrari_localization
{
    struct StallParams
    {
        double window_s = 0.5;
        double min_expected_motion = 0.08;
        double max_still_residual = 0.03;
        double residual_ratio = 0.6;
        double truncation = 0.15;
        double max_range = 8.0;
        double max_segment = 0.5;
        int confirm_scans = 3;
        int release_scans = 2;
        int min_matched_beams = 60;
    };

    struct RangeScan
    {
        double angle_min = 0.0;
        double angle_increment = 0.0;
        std::vector<float> ranges;
    };

    class StallDetector
    {
    public:
        explicit StallDetector(const StallParams &params = StallParams());

        void setSensorPose(const Eigen::Vector2d &position, const Eigen::Matrix2d &rotation);
        void addMotion(double dt, double speed, double yaw_rate);
        bool addScan(double stamp_s, const RangeScan &scan);

        bool stalled() const { return stalled_; }
        double stillSince() const { return still_since_; }
        double expectedMotion() const { return expected_motion_; }
        double stillResidual() const { return still_residual_; }
        double movingResidual() const { return moving_residual_; }

    private:
        struct Sample
        {
            double stamp = 0.0;
            double distance = 0.0;
            double yaw = 0.0;
            std::vector<Eigen::Vector2d> points;
        };

        std::vector<Eigen::Vector2d> toPoints(const RangeScan &scan) const;
        bool surfaceDistance(const Sample &reference, double angle_min, double angle_increment, const Eigen::Vector2d &point, double &distance) const;
        bool compare(const Sample &reference, const RangeScan &scan, double distance, double yaw);
        void release();

        StallParams params_;
        Eigen::Vector2d sensor_position_ = Eigen::Vector2d::Zero();
        Eigen::Matrix2d sensor_rotation_ = Eigen::Matrix2d::Identity();
        std::deque<Sample> history_;
        double distance_ = 0.0;
        double yaw_ = 0.0;
        double expected_motion_ = 0.0;
        double still_residual_ = 0.0;
        double moving_residual_ = 0.0;
        double still_since_ = 0.0;
        int still_count_ = 0;
        int moving_count_ = 0;
        bool stalled_ = false;
    };
}
