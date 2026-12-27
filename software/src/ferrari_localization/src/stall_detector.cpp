#include "ferrari_localization/stall_detector.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ferrari_localization
{
    StallDetector::StallDetector(const StallParams &params) : params_(params) {}

    void StallDetector::setSensorPose(const Eigen::Vector2d &position, const Eigen::Matrix2d &rotation)
    {
        sensor_position_ = position;
        sensor_rotation_ = rotation;
    }

    void StallDetector::addMotion(double dt, double speed, double yaw_rate)
    {
        distance_ += speed * dt;
        yaw_ += yaw_rate * dt;
    }

    void StallDetector::release()
    {
        stalled_ = false;
        still_count_ = 0;
        moving_count_ = 0;
    }

    std::vector<Eigen::Vector2d> StallDetector::toPoints(const RangeScan &scan) const
    {
        const double nan = std::numeric_limits<double>::quiet_NaN();
        std::vector<Eigen::Vector2d> points(scan.ranges.size(), Eigen::Vector2d(nan, nan));
        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const double range = scan.ranges[i];
            if (std::isfinite(range) && range > 0.0 && range <= params_.max_range)
            {
                const double angle = scan.angle_min + scan.angle_increment * static_cast<double>(i);
                points[i] = Eigen::Vector2d(range * std::cos(angle), range * std::sin(angle));
            }
        }
        return points;
    }

    bool StallDetector::surfaceDistance(const Sample &reference, double angle_min, double angle_increment, const Eigen::Vector2d &point, double &distance) const
    {
        const int count = static_cast<int>(reference.points.size());
        if (count < 2)
        {
            return false;
        }
        const double offset = std::remainder(std::atan2(point.y(), point.x()) - angle_min - M_PI, 2.0 * M_PI) + M_PI;
        const int centre = static_cast<int>(std::floor(offset / angle_increment));

        double best = std::numeric_limits<double>::infinity();
        for (int k = centre - 4; k < centre + 4; ++k)
        {
            const Eigen::Vector2d &a = reference.points[((k % count) + count) % count];
            const Eigen::Vector2d &b = reference.points[(((k + 1) % count) + count) % count];
            const Eigen::Vector2d segment = b - a;
            const double length = segment.squaredNorm();
            if (!(length <= params_.max_segment * params_.max_segment))
            {
                continue;
            }
            const double t = length > 0.0 ? std::clamp((point - a).dot(segment) / length, 0.0, 1.0) : 0.0;
            best = std::min(best, (point - a - t * segment).norm());
        }
        distance = std::min(best, params_.truncation);
        return std::isfinite(best);
    }

    bool StallDetector::compare(const Sample &reference, const RangeScan &scan, double distance, double yaw)
    {
        const Eigen::Matrix2d turn = Eigen::Rotation2Dd(yaw).toRotationMatrix();
        const Eigen::Vector2d travel = Eigen::Rotation2Dd(0.5 * yaw) * Eigen::Vector2d(distance, 0.0);

        double still = 0.0, moving = 0.0;
        int matched = 0;
        for (const auto &point : toPoints(scan))
        {
            if (!point.allFinite())
            {
                continue;
            }
            const Eigen::Vector2d rotated = turn * (sensor_position_ + sensor_rotation_ * point);
            double a = 0.0, b = 0.0;
            if (surfaceDistance(reference, scan.angle_min, scan.angle_increment, sensor_rotation_.transpose() * (rotated - sensor_position_), a) &&
                surfaceDistance(reference, scan.angle_min, scan.angle_increment, sensor_rotation_.transpose() * (rotated + travel - sensor_position_), b))
            {
                still += a;
                moving += b;
                ++matched;
            }
        }
        if (matched < params_.min_matched_beams)
        {
            return false;
        }
        still_residual_ = still / matched;
        moving_residual_ = moving / matched;
        return true;
    }

    bool StallDetector::addScan(double stamp_s, const RangeScan &scan)
    {
        if (!history_.empty() && (stamp_s <= history_.back().stamp || stamp_s - history_.back().stamp > 2.0 * params_.window_s))
        {
            history_.clear();
            release();
        }

        while (history_.size() > 1 && stamp_s - history_[1].stamp >= params_.window_s - 1e-3)
        {
            history_.pop_front();
        }

        if (!history_.empty() && stamp_s - history_.front().stamp >= params_.window_s - 1e-3)
        {
            const Sample &reference = history_.front();
            const double distance = distance_ - reference.distance;
            expected_motion_ = std::abs(distance);
            if (expected_motion_ < params_.min_expected_motion)
            {
                release();
            }
            else if (compare(reference, scan, distance, yaw_ - reference.yaw))
            {
                const bool still = still_residual_ <= params_.max_still_residual && still_residual_ <= params_.residual_ratio * moving_residual_;
                const bool moved = still_residual_ > params_.max_still_residual || moving_residual_ < params_.residual_ratio * still_residual_;
                if (still && still_count_ == 0)
                {
                    still_since_ = reference.stamp;
                }
                still_count_ = still ? still_count_ + 1 : 0;
                moving_count_ = moved ? moving_count_ + 1 : 0;
                if (still_count_ >= params_.confirm_scans)
                {
                    stalled_ = true;
                }
                if (moving_count_ >= params_.release_scans)
                {
                    stalled_ = false;
                }
            }
        }

        history_.push_back({stamp_s, distance_, yaw_, toPoints(scan)});
        return stalled_;
    }
}
