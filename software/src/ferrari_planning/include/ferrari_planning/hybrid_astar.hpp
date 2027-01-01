#pragma once

#include <optional>
#include <vector>

#include "ferrari_planning/cost_grid.hpp"

namespace ferrari_planning
{
    struct PlannerPose
    {
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
    };

    struct Point
    {
        double x = 0.0;
        double y = 0.0;
    };

    struct BodyShape
    {
        double front = 0.307;
        double rear = 0.069;
        double width = 0.17;
    };

    struct HybridAStarParams
    {
        double wheelbase = 0.218;
        double max_steering_angle = 0.3448;
        double step = 0.25;
        double short_step = 0.10;
        int steering_samples_per_side = 2;
        double lethal_threshold = 99.0;
        double cost_weight = 8.0;
        double steer_penalty = 0.3;
        double steer_change_penalty = 0.5;
        double corner_penalty = 30.0;
        double goal_tolerance = 0.15;
        double goal_yaw_tolerance = 0.25;
        bool use_goal_yaw = true;
        double fallback_radius = 0.3;
        double fallback_heading_weight = 2.0;
        int fallback_expansions = 3000;
        double shot_distance = 4.0;
        double shot_always_distance = 1.0;
        int shot_interval = 8;
        double steering_margin = 0.75;
        double xy_resolution = 0.05;
        int yaw_bins = 72;
        int max_expansions = 60000;
        double heuristic_weight = 1.2;
        std::vector<double> footprint_offsets{0.0, 0.06, 0.12, 0.18, 0.24};
        BodyShape body;
        double output_spacing = 0.05;
        double escape_radius = 0.4;
        bool allow_reverse = false;
        double reverse_penalty = 4.0;
        double switch_penalty = 0.5;
        int shot_extra_expansions = 500;
        double goal_search_radius = 0.5;
    };

    struct PlanResult
    {
        bool success = false;
        bool exact = false;
        std::vector<PlannerPose> path;
        int expansions = 0;
    };

    bool footprintCollides(const CostGrid &grid, const PlannerPose &pose, const HybridAStarParams &params);

    std::optional<PlannerPose> nearestFreePose(const CostGrid &grid, const PlannerPose &goal, const PlannerPose &start, const HybridAStarParams &params);

    PlanResult planHybridAStar(const CostGrid &grid, const PlannerPose &start, const PlannerPose &goal, const HybridAStarParams &params);
}
