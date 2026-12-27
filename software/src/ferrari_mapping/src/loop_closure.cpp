#include "ferrari_mapping/loop_closure.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <tuple>

namespace ferrari_mapping
{
    LoopClosure::LoopClosure(const LoopParams &params, const MatcherParams &matcher, double likelihood_sigma)
        : params_(params), matcher_(matcher), likelihood_sigma_(likelihood_sigma) {}

    void LoopClosure::clear()
    {
        keyframes_.clear();
        drawn_.clear();
        graph_.clear();
        last_attempt_path_ = 0.0;
        chain_broken_ = false;
    }

    Pose2D LoopClosure::latestPose() const
    {
        return keyframes_.empty() ? Pose2D{} : keyframes_.back().pose;
    }

    void LoopClosure::addKeyframe(const std::vector<Eigen::Vector2d> &points_base, const Eigen::Vector2d &sensor_origin_base, const Pose2D &pose_map, const Pose2D &pose_odom)
    {
        Keyframe keyframe{pose_map, pose_odom, sensor_origin_base, points_base, 0.0};
        const size_t index = graph_.addNode(pose_map);
        if (!keyframes_.empty())
        {
            const Keyframe &previous = keyframes_.back();
            const Pose2D travelled = compose(inverse(previous.odom), pose_odom);
            const double distance = std::hypot(travelled.x, travelled.y);
            keyframe.path = previous.path + distance;

            GraphEdge edge{index - 1, index, compose(inverse(previous.pose), pose_map), 0.02, 0.01, false};
            if (chain_broken_)
            {
                edge.measurement = travelled;
                edge.translation_sigma = 0.1 + 0.2 * distance;
                edge.rotation_sigma = 0.1;
            }
            graph_.addEdge(edge);
        }
        chain_broken_ = false;
        keyframes_.push_back(std::move(keyframe));
        drawn_.push_back(pose_map);
    }

    void LoopClosure::draw(OccupancyGrid &grid, const Keyframe &keyframe, const Pose2D &pose) const
    {
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        const auto toWorld = [&](const Eigen::Vector2d &p)
        {
            return Eigen::Vector2d(pose.x + c * p.x() - s * p.y(), pose.y + s * p.x() + c * p.y());
        };
        std::vector<Eigen::Vector2d> hits;
        hits.reserve(keyframe.points.size());
        for (const auto &p : keyframe.points)
        {
            hits.push_back(toWorld(p));
        }
        grid.integrate(toWorld(keyframe.sensor_origin), hits);
    }

    void LoopClosure::redraw(OccupancyGrid &grid) const
    {
        std::map<std::tuple<int, int, int>, int> used;
        for (const auto &keyframe : keyframes_)
        {
            const auto cell = std::make_tuple(static_cast<int>(std::floor(keyframe.pose.x / 0.2)), static_cast<int>(std::floor(keyframe.pose.y / 0.2)),
                                              static_cast<int>(std::floor(keyframe.pose.yaw / 0.25)));
            if (++used[cell] <= 2)
            {
                draw(grid, keyframe, keyframe.pose);
            }
        }
    }

    bool LoopClosure::close(const GridParams &grid_params)
    {
        if (!params_.enabled || keyframes_.size() < 2)
        {
            return false;
        }
        const size_t latest = keyframes_.size() - 1;
        const Keyframe &current = keyframes_[latest];
        if (current.path - last_attempt_path_ < params_.attempt_spacing)
        {
            return false;
        }

        double nearest = params_.search_radius;
        size_t candidate = latest;
        for (size_t i = 0; i < latest && current.path - keyframes_[i].path > params_.min_path; ++i)
        {
            const double distance = std::hypot(keyframes_[i].pose.x - current.pose.x, keyframes_[i].pose.y - current.pose.y);
            if (distance < nearest)
            {
                nearest = distance;
                candidate = i;
            }
        }
        if (candidate == latest)
        {
            return false;
        }
        last_attempt_path_ = current.path;

        const Keyframe &old = keyframes_[candidate];
        GridParams local = grid_params;
        local.size_x_m = local.size_y_m = 30.0;
        local.origin_x = std::floor((old.pose.x - 15.0) / local.resolution) * local.resolution;
        local.origin_y = std::floor((old.pose.y - 15.0) / local.resolution) * local.resolution;
        OccupancyGrid submap(local);
        for (const auto &keyframe : keyframes_)
        {
            if (std::abs(keyframe.path - old.path) <= params_.submap_path)
            {
                draw(submap, keyframe, keyframe.pose);
            }
        }

        LikelihoodField coarse, fine;
        coarse.update(submap, old.pose.x, old.pose.y, 15.0, 2.0 * likelihood_sigma_);
        fine.update(submap, old.pose.x, old.pose.y, 15.0, likelihood_sigma_);

        std::vector<MatchResult> refined;
        for (const auto &found : matcher_.search(coarse, current.points, current.pose, params_.window, 3))
        {
            refined.push_back(matcher_.match(fine, current.points, found.pose));
        }
        const auto best = std::max_element(refined.begin(), refined.end(), [](const MatchResult &a, const MatchResult &b)
                                           { return a.score < b.score; });
        if (best == refined.end())
        {
            return false;
        }
        const Agreement agreement = assess(submap, fine, current.points, best->pose);
        if (agreement.known_ratio < params_.accept_known_ratio || agreement.inlier_ratio < params_.accept_inlier_ratio || best->score < params_.accept_score * agreement.known_ratio)
        {
            return false;
        }
        for (const auto &other : refined)
        {
            if (distinctPoses(best->pose, other.pose) && other.score > params_.ambiguity_ratio * best->score)
            {
                return false;
            }
        }

        last_attempt_path_ = current.path + params_.settled_spacing - params_.attempt_spacing;
        graph_.addEdge({candidate, latest, compose(inverse(old.pose), best->pose), 0.05, 0.02, true});
        if (!graph_.optimize())
        {
            return false;
        }

        bool moved = false;
        for (size_t i = 0; i < keyframes_.size(); ++i)
        {
            const Pose2D &pose = graph_.node(i);
            keyframes_[i].pose = pose;
            moved = moved || std::hypot(pose.x - drawn_[i].x, pose.y - drawn_[i].y) > params_.min_correction_m ||
                    std::abs(normalizeAngle(pose.yaw - drawn_[i].yaw)) > params_.min_correction_rad;
        }
        if (!moved)
        {
            return false;
        }
        for (size_t i = 0; i < keyframes_.size(); ++i)
        {
            drawn_[i] = keyframes_[i].pose;
        }
        ++loops_;
        return true;
    }
}
