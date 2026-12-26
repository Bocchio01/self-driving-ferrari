#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

#include "ferrari_planning/hybrid_astar.hpp"

namespace ferrari_planning
{
    inline int motionDirection(const PlannerPose &from, const PlannerPose &to, int fallback = 1)
    {
        const double dx = to.x - from.x, dy = to.y - from.y;
        if (std::hypot(dx, dy) < 1.0e-4)
        {
            return fallback;
        }
        const double heading = from.yaw + 0.5 * std::remainder(to.yaw - from.yaw, 2.0 * M_PI);
        return dx * std::cos(heading) + dy * std::sin(heading) >= 0.0 ? 1 : -1;
    }

    inline std::vector<size_t> segmentEnds(const std::vector<PlannerPose> &path)
    {
        std::vector<size_t> ends;
        int direction = 0;
        for (size_t i = 1; i < path.size(); ++i)
        {
            const int next = motionDirection(path[i - 1], path[i], direction == 0 ? 1 : direction);
            if (direction != 0 && next != direction)
            {
                ends.push_back(i - 1);
            }
            direction = next;
        }
        if (!path.empty())
        {
            ends.push_back(path.size() - 1);
        }
        return ends;
    }
}
