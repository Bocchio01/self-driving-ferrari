#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "ferrari_mapping/loop_closure.hpp"
#include "ferrari_mapping/occupancy_grid.hpp"
#include "ferrari_mapping/pose2d.hpp"
#include "ferrari_mapping/scan_matcher.hpp"

namespace ferrari_mapping
{
    struct SlamParams
    {
        GridParams grid;
        MatcherParams matcher;
        double likelihood_sigma = 0.10;
        double likelihood_radius = 14.0;
        double keyframe_distance = 0.10;
        double keyframe_angle = 0.087;
        double still_distance = 0.02;
        double still_angle = 0.035;
        int still_refresh_scans = 10;
        int bootstrap_scans = 3;
        bool mapping = true;
        bool relocalization = true;
        double lost_inlier_ratio = 0.5;
        int lost_scans = 5;
        int relocalize_interval = 5;
        double map_inlier_ratio = 0.9;
        double accept_score = 0.5;
        double accept_inlier_ratio = 0.75;
        double accept_known_ratio = 0.6;
        double ambiguity_ratio = 0.85;
        SearchWindow narrow_search{1.5, 0.8, 0.10, 0.05};
        SearchWindow wide_search{4.0, 3.14159, 0.15, 0.07};
        LoopParams loop;
    };

    struct SlamResult
    {
        Pose2D pose_map;
        Pose2D map_to_odom;
        double score = 0.0;
        bool matched = false;
        bool keyframe = false;
        bool refreshed = false;
        double inlier_ratio = 1.0;
        bool suspect = false;
        bool lost = false;
        bool relocalized = false;
        bool loop_closed = false;
        double loop_correction = 0.0;
    };

    class SlamCore
    {
    public:
        explicit SlamCore(const SlamParams &params = SlamParams());

        SlamResult process(const std::vector<Eigen::Vector2d> &points_base, const Eigen::Vector2d &sensor_origin_base, const Pose2D &pose_odom);

        void setMapToOdom(const Pose2D &map_to_odom) { map_to_odom_ = map_to_odom; }
        void setMapping(bool mapping) { params_.mapping = mapping; }
        void setGrid(const OccupancyGrid &grid);
        void reset();
        const OccupancyGrid &grid() const { return grid_; }
        const Pose2D &mapToOdom() const { return map_to_odom_; }
        size_t keyframeCount() const { return keyframes_; }
        size_t relocalizationCount() const { return relocalizations_; }
        size_t loopCount() const { return loop_closure_.loopCount(); }

    private:
        bool locate(const std::vector<Eigen::Vector2d> &points_base, const Pose2D &center, const SearchWindow &window, Pose2D &found) const;
        void integrate(const std::vector<Eigen::Vector2d> &points_base, const Eigen::Vector2d &sensor_origin_base, const Pose2D &pose_map);
        void insert(const std::vector<Eigen::Vector2d> &points_base, const Eigen::Vector2d &sensor_origin_base, const Pose2D &pose_map);
        bool refreshWhileStill(const std::vector<Eigen::Vector2d> &points_base, const Eigen::Vector2d &sensor_origin_base, const Pose2D &pose_odom, const SlamResult &result);

        SlamParams params_;
        OccupancyGrid grid_;
        LikelihoodField field_;
        ScanMatcher matcher_;
        Pose2D map_to_odom_;
        Pose2D last_keyframe_;
        bool has_keyframe_ = false;
        Pose2D still_odom_;
        Pose2D still_pose_;
        int still_scans_ = 0;
        size_t keyframes_ = 0;
        int scans_ = 0;
        int suspect_scans_ = 0;
        int attempts_ = 0;
        size_t relocalizations_ = 0;
        LoopClosure loop_closure_;
        bool loaded_ = false;
    };

    bool saveMap(const OccupancyGrid &grid, const std::string &prefix);
    bool loadMap(const std::string &yaml_path, OccupancyGrid &grid);
}
