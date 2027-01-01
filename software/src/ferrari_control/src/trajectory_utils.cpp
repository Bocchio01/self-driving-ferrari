#include "ferrari_control/trajectory_utils.hpp"
#include <algorithm>
#include <limits>

namespace ferrari_control::trajectory_utils
{
    inline double durationToSec(const builtin_interfaces::msg::Duration &d)
    {
        return d.sec + d.nanosec * 1e-9;
    }

    static double getYawFromPose(const geometry_msgs::msg::Pose &pose)
    {
        double siny_cosp = 2.0 * (pose.orientation.w * pose.orientation.z + pose.orientation.x * pose.orientation.y);
        double cosy_cosp = 1.0 - 2.0 * (pose.orientation.y * pose.orientation.y + pose.orientation.z * pose.orientation.z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    static double normalizeAngle(double angle)
    {
        while (angle > M_PI)
            angle -= 2.0 * M_PI;
        while (angle < -M_PI)
            angle += 2.0 * M_PI;
        return angle;
    }

    FrenetError computeFrenetError(
        const geometry_msgs::msg::Pose &pose,
        const ferrari_planning::msg::Trajectory &aligned_trajectory)
    {
        FrenetError err{0.0, 0.0, 0.0};
        if (aligned_trajectory.points.empty())
        {
            return err;
        }

        const auto &ref_point = aligned_trajectory.points.front();
        double ref_yaw = getYawFromPose(ref_point.pose);
        double current_yaw = getYawFromPose(pose);

        double dx = pose.position.x - ref_point.pose.position.x;
        double dy = pose.position.y - ref_point.pose.position.y;

        // Project Cartesian errors into the Frenet frame
        err.s = dx * std::cos(ref_yaw) + dy * std::sin(ref_yaw);
        err.d = -dx * std::sin(ref_yaw) + dy * std::cos(ref_yaw);
        err.mu = normalizeAngle(current_yaw - ref_yaw);

        return err;
    }

    ferrari_planning::msg::Trajectory getTrajectoryHorizonBySpace(
        const geometry_msgs::msg::Pose &pose,
        const ferrari_planning::msg::Trajectory &trajectory,
        int horizon_steps)
    {
        ferrari_planning::msg::Trajectory horizon;
        horizon.header = trajectory.header;

        if (trajectory.points.empty())
            return horizon;

        size_t nearest_idx = 0;
        double min_dist_sq = std::numeric_limits<double>::max();

        for (size_t i = 0; i < trajectory.points.size(); ++i)
        {
            double dx = pose.position.x - trajectory.points[i].pose.position.x;
            double dy = pose.position.y - trajectory.points[i].pose.position.y;
            double dist_sq = dx * dx + dy * dy;

            if (dist_sq < min_dist_sq)
            {
                min_dist_sq = dist_sq;
                nearest_idx = i;
            }
        }

        size_t end_idx = std::min(trajectory.points.size(), nearest_idx + horizon_steps);
        horizon.points.assign(
            trajectory.points.begin() + nearest_idx,
            trajectory.points.begin() + end_idx);

        return horizon;
    }

    std::vector<ferrari_planning::msg::TrajectoryPoint> getResampledSpatioTemporalHorizon(
        const ferrari_planning::msg::Trajectory &trajectory,
        const geometry_msgs::msg::Pose &current_pose,
        double dt,
        int horizon_steps)
    {
        std::vector<ferrari_planning::msg::TrajectoryPoint> horizon;

        if (trajectory.points.empty())
        {
            return horizon;
        }
        if (trajectory.points.size() == 1)
        {
            horizon.assign(horizon_steps, trajectory.points.front());
            return horizon;
        }

        // Step 1: Spatial Anchoring - Find the closest geographical point
        size_t nearest_idx = 0;
        double min_dist_sq = std::numeric_limits<double>::max();

        for (size_t i = 0; i < trajectory.points.size(); ++i)
        {
            double dx = current_pose.position.x - trajectory.points[i].pose.position.x;
            double dy = current_pose.position.y - trajectory.points[i].pose.position.y;
            double dist_sq = dx * dx + dy * dy;

            if (dist_sq < min_dist_sq)
            {
                min_dist_sq = dist_sq;
                nearest_idx = i;
            }
        }

        // Step 2: Temporal Synchronization - Get the time of the closest point
        double t_start = durationToSec(trajectory.points[nearest_idx].time_from_start);

        // Step 3: Resample using the MPC's dt
        double target_time = 0.0;
        size_t current_search_idx = nearest_idx;

        for (int step = 0; step < horizon_steps; ++step)
        {
            target_time = t_start + (step * dt);

            bool found = false;

            // Slide the search index forward to find the segment containing target_time
            while (current_search_idx < trajectory.points.size() - 1)
            {
                double t1 = durationToSec(trajectory.points[current_search_idx].time_from_start);
                double t2 = durationToSec(trajectory.points[current_search_idx + 1].time_from_start);

                // Handle potential edge case where trajectory planner stacks timestamps
                if (t2 <= t1)
                {
                    current_search_idx++;
                    continue;
                }

                if (target_time >= t1 && target_time <= t2)
                {
                    double alpha = (target_time - t1) / (t2 - t1);
                    horizon.push_back(interpolatePoints(trajectory.points[current_search_idx], trajectory.points[current_search_idx + 1], alpha));
                    found = true;
                    break;
                }
                else if (target_time > t2)
                {
                    // Target time is further ahead, move to the next segment
                    current_search_idx++;
                }
                else
                {
                    // Target time is somehow behind (shouldn't happen with positive dt), clamp to t1
                    horizon.push_back(trajectory.points[current_search_idx]);
                    found = true;
                    break;
                }
            }

            // Pad if the target time exceeds the end of the provided local trajectory
            if (!found)
            {
                horizon.push_back(trajectory.points.back());
            }
        }

        return horizon;
    }

    ferrari_planning::msg::TrajectoryPoint interpolatePoints(
        const ferrari_planning::msg::TrajectoryPoint &a,
        const ferrari_planning::msg::TrajectoryPoint &b,
        double alpha)
    {
        ferrari_planning::msg::TrajectoryPoint p;

        // Position
        p.pose.position.x = a.pose.position.x + alpha * (b.pose.position.x - a.pose.position.x);
        p.pose.position.y = a.pose.position.y + alpha * (b.pose.position.y - a.pose.position.y);

        // Orientation
        double yaw_a = getYawFromPose(a.pose);
        double yaw_b = getYawFromPose(b.pose);
        double yaw_diff = normalizeAngle(yaw_b - yaw_a);
        double yaw_p = normalizeAngle(yaw_a + alpha * yaw_diff);

        p.pose.orientation.w = std::cos(yaw_p * 0.5);
        p.pose.orientation.z = std::sin(yaw_p * 0.5);
        p.pose.orientation.x = 0.0;
        p.pose.orientation.y = 0.0;

        // Velocity (assuming twist.linear.x or a dedicated velocity field)
        p.velocity.linear.x = a.velocity.linear.x + alpha * (b.velocity.linear.x - a.velocity.linear.x);
        p.velocity.linear.y = a.velocity.linear.y + alpha * (b.velocity.linear.y - a.velocity.linear.y);
        p.velocity.linear.z = a.velocity.linear.z + alpha * (b.velocity.linear.z - a.velocity.linear.z);
        p.velocity.angular.x = a.velocity.angular.x + alpha * (b.velocity.angular.x - a.velocity.angular.x);
        p.velocity.angular.y = a.velocity.angular.y + alpha * (b.velocity.angular.y - a.velocity.angular.y);
        p.velocity.angular.z = a.velocity.angular.z + alpha * (b.velocity.angular.z - a.velocity.angular.z);
        p.time_from_start = a.time_from_start; // Simplified handling of timestamp

        return p;
    }

    bool isReversing(const ferrari_planning::msg::Trajectory &trajectory)
    {
        return std::any_of(trajectory.points.begin(), trajectory.points.end(), [](const auto &point)
                           { return point.velocity.linear.x < -1.0e-3; });
    }

    double calculateCrossTrackError(const ferrari_planning::msg::Trajectory &trajectory, const geometry_msgs::msg::Pose &pose)
    {
        auto aligned = getTrajectoryHorizonBySpace(pose, trajectory, 2);
        return computeFrenetError(pose, aligned).d;
    }

    double calculateHeadingError(const ferrari_planning::msg::Trajectory &trajectory, const geometry_msgs::msg::Pose &pose)
    {
        auto aligned = getTrajectoryHorizonBySpace(pose, trajectory, 2);
        return computeFrenetError(pose, aligned).mu;
    }

    double getTargetVelocity(const ferrari_planning::msg::Trajectory &trajectory, const geometry_msgs::msg::Pose &pose)
    {
        auto aligned = getTrajectoryHorizonBySpace(pose, trajectory, 2);
        if (aligned.points.empty())
            return 0.0;

        // Returns the reference speed of the closest trajectory point
        return aligned.points.front().velocity.linear.x;
    }

    geometry_msgs::msg::Point getLookaheadPoint(
        const ferrari_planning::msg::Trajectory &trajectory,
        const geometry_msgs::msg::Pose &pose,
        double lookahead_distance)
    {
        geometry_msgs::msg::Point local_target;

        auto horizon = getTrajectoryHorizonBySpace(pose, trajectory, 100);
        if (horizon.points.empty())
            return local_target;

        // Default to the last point in case the path is shorter than lookahead_distance
        size_t target_idx = horizon.points.size() - 1;
        for (size_t i = 0; i < horizon.points.size(); ++i)
        {
            double dx = horizon.points[i].pose.position.x - pose.position.x;
            double dy = horizon.points[i].pose.position.y - pose.position.y;
            double dist = std::hypot(dx, dy);

            if (dist >= lookahead_distance)
            {
                target_idx = i;
                break;
            }
        }

        double target_x = horizon.points[target_idx].pose.position.x;
        double target_y = horizon.points[target_idx].pose.position.y;

        double car_yaw = getYawFromPose(pose);
        double dx = target_x - pose.position.x;
        double dy = target_y - pose.position.y;

        // Rotate into base_link local frame
        local_target.x = dx * std::cos(-car_yaw) - dy * std::sin(-car_yaw);
        local_target.y = dx * std::sin(-car_yaw) + dy * std::cos(-car_yaw);
        local_target.z = 0.0;

        return local_target;
    }

    double velocityAhead(const ferrari_planning::msg::Trajectory &trajectory, const geometry_msgs::msg::Pose &pose, double distance)
    {
        const auto &points = trajectory.points;
        if (points.empty())
        {
            return 0.0;
        }

        size_t nearest = 0;
        double fraction = 0.0;
        double min_distance = std::numeric_limits<double>::max();
        for (size_t i = 0; i + 1 < points.size(); ++i)
        {
            const auto &a = points[i].pose.position;
            const double dx = points[i + 1].pose.position.x - a.x;
            const double dy = points[i + 1].pose.position.y - a.y;
            const double length_sq = dx * dx + dy * dy;
            const double along = length_sq > 1e-12 ? std::clamp(((pose.position.x - a.x) * dx + (pose.position.y - a.y) * dy) / length_sq, 0.0, 1.0) : 0.0;
            const double offset = std::hypot(pose.position.x - a.x - along * dx, pose.position.y - a.y - along * dy);
            if (offset < min_distance)
            {
                min_distance = offset;
                nearest = i;
                fraction = along;
            }
        }

        for (size_t i = nearest; i + 1 < points.size(); ++i)
        {
            const double length = std::hypot(points[i + 1].pose.position.x - points[i].pose.position.x,
                                             points[i + 1].pose.position.y - points[i].pose.position.y);
            const double left = (1.0 - fraction) * length;
            if (distance <= left && length > 1e-6)
            {
                const double at = fraction + distance / length;
                return points[i].velocity.linear.x + at * (points[i + 1].velocity.linear.x - points[i].velocity.linear.x);
            }
            distance -= left;
            fraction = 0.0;
        }
        return points.back().velocity.linear.x;
    }

    double pathCurvature(const ferrari_planning::msg::Trajectory &trajectory, const geometry_msgs::msg::Pose &pose, double preview)
    {
        const auto &points = trajectory.points;
        if (points.size() < 2)
        {
            return 0.0;
        }

        size_t nearest = 0;
        double min_distance = std::numeric_limits<double>::max();
        for (size_t i = 0; i < points.size(); ++i)
        {
            const double offset = std::hypot(pose.position.x - points[i].pose.position.x, pose.position.y - points[i].pose.position.y);
            if (offset < min_distance)
            {
                min_distance = offset;
                nearest = i;
            }
        }
        nearest = std::min(nearest, points.size() - 2);

        double length = 0.0;
        double turn = 0.0;
        for (size_t i = nearest; i + 1 < points.size() && length < preview; ++i)
        {
            length += std::hypot(points[i + 1].pose.position.x - points[i].pose.position.x,
                                 points[i + 1].pose.position.y - points[i].pose.position.y);
            turn += normalizeAngle(getYawFromPose(points[i + 1].pose) - getYawFromPose(points[i].pose));
        }
        if (length < 1e-3)
        {
            return 0.0;
        }
        return (isReversing(trajectory) ? -turn : turn) / length;
    }

    double rampSpeedCommand(double command, double target, double acceleration, double deceleration, double dt)
    {
        const bool speeding_up = command * target >= 0.0 && std::abs(target) > std::abs(command);
        const double limit = (speeding_up ? acceleration : deceleration) * dt;
        return command + std::clamp(target - command, -limit, limit);
    }


    geometry_msgs::msg::Pose predictPose(const geometry_msgs::msg::Pose &pose, double speed, double steering, double target_steering, double wheelbase, double delay)
    {
        if (delay <= 0.0)
        {
            return pose;
        }

        const int steps = static_cast<int>(std::ceil(delay / 0.01));
        const double dt = delay / steps;
        const double blend = 1.0 - std::exp(-dt / delay);
        double x = pose.position.x, y = pose.position.y, yaw = getYawFromPose(pose);
        for (int i = 0; i < steps; ++i)
        {
            steering += (target_steering - steering) * blend;
            yaw += speed * std::tan(steering) / wheelbase * dt;
            x += speed * std::cos(yaw) * dt;
            y += speed * std::sin(yaw) * dt;
        }

        geometry_msgs::msg::Pose predicted = pose;
        predicted.position.x = x;
        predicted.position.y = y;
        predicted.orientation.x = 0.0;
        predicted.orientation.y = 0.0;
        predicted.orientation.z = std::sin(0.5 * yaw);
        predicted.orientation.w = std::cos(0.5 * yaw);
        return predicted;
    }
} // namespace ferrari_control::trajectory_utils