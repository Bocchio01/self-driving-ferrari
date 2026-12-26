#pragma once

#include <array>
#include <vector>

#include "ferrari_planning/hybrid_astar.hpp"

namespace ferrari_planning
{
    struct ReedsSheppPath
    {
        std::array<int, 5> steer{};
        std::array<double, 5> segments{};
        int count = 0;
        double radius = 1.0;

        double length() const;
    };

    std::vector<ReedsSheppPath> reedsSheppPaths(const PlannerPose &start, const PlannerPose &goal, double radius);
    std::vector<PlannerPose> sampleReedsShepp(const ReedsSheppPath &path, const PlannerPose &start, double spacing);
    PlannerPose advanceArc(const PlannerPose &pose, double curvature, double distance);
}
