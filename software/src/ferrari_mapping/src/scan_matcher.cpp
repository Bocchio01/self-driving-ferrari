#include "ferrari_mapping/scan_matcher.hpp"

#include <algorithm>
#include <cmath>

namespace ferrari_mapping
{
    ScanMatcher::ScanMatcher(const MatcherParams &params) : params_(params) {}

    double ScanMatcher::dataScore(const LikelihoodField &field, const std::vector<Eigen::Vector2d> &points, const Pose2D &pose, bool smooth) const
    {
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        double sum = 0.0;
        for (const auto &p : points)
        {
            const double wx = pose.x + c * p.x() - s * p.y();
            const double wy = pose.y + s * p.x() + c * p.y();
            sum += smooth ? field.bilinear(wx, wy) : field.nearest(wx, wy);
        }
        return points.empty() ? 0.0 : sum / static_cast<double>(points.size());
    }

    double ScanMatcher::objective(const LikelihoodField &field, const std::vector<Eigen::Vector2d> &points, const Pose2D &pose, const Pose2D &prediction, bool smooth) const
    {
        const double dx = pose.x - prediction.x, dy = pose.y - prediction.y;
        const double dyaw = normalizeAngle(pose.yaw - prediction.yaw);
        const double penalty = 0.5 * params_.prior_weight * ((dx * dx + dy * dy) / (params_.prior_sigma_xy * params_.prior_sigma_xy) + dyaw * dyaw / (params_.prior_sigma_yaw * params_.prior_sigma_yaw));
        return dataScore(field, points, pose, smooth) - penalty;
    }

    MatchResult ScanMatcher::match(const LikelihoodField &field, const std::vector<Eigen::Vector2d> &points_base, const Pose2D &prediction) const
    {
        MatchResult result;
        result.pose = prediction;
        if (field.empty() || points_base.empty())
        {
            return result;
        }

        std::vector<Eigen::Vector2d> coarse_points;
        const size_t stride = std::max<size_t>(1, points_base.size() / static_cast<size_t>(params_.coarse_max_points));
        for (size_t i = 0; i < points_base.size(); i += stride)
        {
            coarse_points.push_back(points_base[i]);
        }

        auto search = [&](const std::vector<Eigen::Vector2d> &points, const Pose2D &center, double linear, double angular, double step, double angle_step, bool smooth, Pose2D &best_pose, double &best_value)
        {
            const int nxy = static_cast<int>(std::round(linear / step));
            const int nth = static_cast<int>(std::round(angular / angle_step));
            for (int it = -nth; it <= nth; ++it)
            {
                for (int ix = -nxy; ix <= nxy; ++ix)
                {
                    for (int iy = -nxy; iy <= nxy; ++iy)
                    {
                        const Pose2D candidate{center.x + ix * step, center.y + iy * step, normalizeAngle(center.yaw + it * angle_step)};
                        const double value = objective(field, points, candidate, prediction, smooth);
                        if (value > best_value)
                        {
                            best_value = value;
                            best_pose = candidate;
                        }
                    }
                }
            }
        };

        Pose2D best = prediction;
        double best_value = -1e9;
        search(coarse_points, prediction, params_.linear_window, params_.angular_window, params_.coarse_step, params_.coarse_angle_step, false, best, best_value);

        std::vector<Eigen::Vector2d> fine_points;
        const size_t fine_stride = std::max<size_t>(1, points_base.size() / static_cast<size_t>(params_.fine_max_points));
        for (size_t i = 0; i < points_base.size(); i += fine_stride)
        {
            fine_points.push_back(points_base[i]);
        }

        Pose2D refined = best;
        double refined_value = -1e9;
        search(fine_points, best, params_.coarse_step, params_.coarse_angle_step, params_.fine_step, params_.fine_angle_step, true, refined, refined_value);

        result.pose = refined;
        result.score = dataScore(field, points_base, refined, true);
        result.ok = result.score >= params_.min_score;
        return result;
    }

    bool distinctPoses(const Pose2D &a, const Pose2D &b)
    {
        return std::hypot(a.x - b.x, a.y - b.y) > 0.3 || std::abs(normalizeAngle(a.yaw - b.yaw)) > 0.2;
    }

    std::vector<MatchResult> ScanMatcher::search(const LikelihoodField &field, const std::vector<Eigen::Vector2d> &points_base, const Pose2D &center, const SearchWindow &window, size_t count) const
    {
        std::vector<MatchResult> selected;
        if (field.empty() || points_base.empty())
        {
            return selected;
        }

        std::vector<Eigen::Vector2d> points;
        const size_t stride = std::max<size_t>(1, points_base.size() / 72);
        for (size_t i = 0; i < points_base.size(); i += stride)
        {
            points.push_back(points_base[i]);
        }

        const int nxy = static_cast<int>(std::round(window.linear / window.step));
        const int nth = static_cast<int>(std::round(window.angular / window.angle_step));
        const int block = std::max(1, static_cast<int>(std::round(0.3 / window.step)));
        const int blocks = (2 * nxy + 1 + block - 1) / block;
        const int turn_block = std::max(1, static_cast<int>(std::round(0.2 / window.angle_step)));

        std::vector<MatchResult> best(static_cast<size_t>(blocks) * blocks);
        std::vector<MatchResult> candidates;
        std::vector<Eigen::Vector2d> rotated(points.size());
        for (int it = -nth; it <= nth; ++it)
        {
            if ((it + nth) % turn_block == 0)
            {
                for (const auto &b : best)
                {
                    if (b.score > 0.0)
                    {
                        candidates.push_back(b);
                    }
                }
                std::fill(best.begin(), best.end(), MatchResult());
            }
            const double yaw = normalizeAngle(center.yaw + it * window.angle_step);
            const double c = std::cos(yaw), s = std::sin(yaw);
            for (size_t i = 0; i < points.size(); ++i)
            {
                rotated[i] = Eigen::Vector2d(c * points[i].x() - s * points[i].y(), s * points[i].x() + c * points[i].y());
            }
            for (int ix = -nxy; ix <= nxy; ++ix)
            {
                for (int iy = -nxy; iy <= nxy; ++iy)
                {
                    const double x = center.x + ix * window.step, y = center.y + iy * window.step;
                    double sum = 0.0;
                    for (const auto &p : rotated)
                    {
                        sum += field.nearest(x + p.x(), y + p.y());
                    }
                    const double score = sum / static_cast<double>(points.size());
                    MatchResult &slot = best[static_cast<size_t>((ix + nxy) / block) * blocks + (iy + nxy) / block];
                    if (score > slot.score)
                    {
                        slot = {{x, y, yaw}, score, true};
                    }
                }
            }
        }
        for (const auto &b : best)
        {
            if (b.score > 0.0)
            {
                candidates.push_back(b);
            }
        }

        std::sort(candidates.begin(), candidates.end(), [](const MatchResult &a, const MatchResult &b)
                  { return a.score > b.score; });
        for (const auto &candidate : candidates)
        {
            const bool separate = std::all_of(selected.begin(), selected.end(), [&](const MatchResult &other)
                                              { return distinctPoses(candidate.pose, other.pose); });
            if (separate)
            {
                selected.push_back(candidate);
                if (selected.size() >= count)
                {
                    break;
                }
            }
        }
        return selected;
    }

    Agreement assess(const OccupancyGrid &grid, const LikelihoodField &field, const std::vector<Eigen::Vector2d> &points_base, const Pose2D &pose)
    {
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        const double inlier_value = std::exp(-0.5 * 1.5 * 1.5);
        size_t known = 0, inliers = 0;
        for (const auto &p : points_base)
        {
            const double x = pose.x + c * p.x() - s * p.y(), y = pose.y + s * p.x() + c * p.y();
            int ix, iy;
            if (!grid.worldToCell(x, y, ix, iy) || grid.logOdds().at<float>(iy, ix) == 0.0f)
            {
                continue;
            }
            ++known;
            inliers += field.bilinear(x, y) >= inlier_value ? 1 : 0;
        }
        Agreement agreement;
        if (!points_base.empty())
        {
            agreement.known_ratio = static_cast<double>(known) / points_base.size();
        }
        if (known >= std::max<size_t>(50, points_base.size() / 5))
        {
            agreement.inlier_ratio = static_cast<double>(inliers) / known;
        }
        return agreement;
    }
}
