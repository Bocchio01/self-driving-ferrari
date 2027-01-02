#pragma once

#include <vector>

#include <Eigen/Dense>

#include "ferrari_mapping/occupancy_grid.hpp"
#include "ferrari_mapping/pose2d.hpp"
#include "ferrari_mapping/pose_graph.hpp"
#include "ferrari_mapping/scan_matcher.hpp"

namespace ferrari_mapping
{
    struct LoopParams
    {
        bool enabled = true;
        double search_radius = 2.5;
        double min_path = 6.0;
        double attempt_spacing = 1.0;
        double settled_spacing = 3.0;
        double submap_path = 2.0;
        double accept_score = 0.6;
        double accept_inlier_ratio = 0.7;
        double accept_known_ratio = 0.5;
        double ambiguity_ratio = 0.85;
        double min_correction_m = 0.08;
        double min_correction_rad = 0.03;
        SearchWindow window{0.6, 0.2, 0.10, 0.05};
    };

    class LoopClosure
    {
    public:
        LoopClosure(const LoopParams &params, const MatcherParams &matcher, double likelihood_sigma);

        void addKeyframe(const std::vector<Eigen::Vector2d> &points_base, const Eigen::Vector2d &sensor_origin_base, const Pose2D &pose_map, const Pose2D &pose_odom);
        void breakChain() { chain_broken_ = true; }
        bool close(const GridParams &grid_params);
        void redraw(OccupancyGrid &grid) const;
        void clear();

        Pose2D latestPose() const;
        size_t size() const { return keyframes_.size(); }
        size_t loopCount() const { return loops_; }

    private:
        struct Keyframe
        {
            Pose2D pose;
            Pose2D odom;
            Eigen::Vector2d sensor_origin;
            std::vector<Eigen::Vector2d> points;
            double path = 0.0;
        };

        void draw(OccupancyGrid &grid, const Keyframe &keyframe, const Pose2D &pose) const;

        LoopParams params_;
        ScanMatcher matcher_;
        double likelihood_sigma_;
        std::vector<Keyframe> keyframes_;
        std::vector<Pose2D> drawn_;
        PoseGraph graph_;
        double last_attempt_path_ = 0.0;
        bool chain_broken_ = false;
        size_t loops_ = 0;
    };
}
