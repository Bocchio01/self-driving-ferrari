#pragma once

#include <cstddef>
#include <vector>

#include "ferrari_planning/hybrid_astar.hpp"

namespace ferrari_planning
{
    double bodyGap(const PlannerPose &pose, const std::vector<Point> &points, const BodyShape &body);

    int pointsInside(const PlannerPose &pose, const std::vector<Point> &points, const BodyShape &body);

    size_t clearPrefix(const std::vector<PlannerPose> &path, const PlannerPose &car, const std::vector<Point> &points, const BodyShape &body, double margin);
}
