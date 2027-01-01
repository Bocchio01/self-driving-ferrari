#include "ferrari_planning/clearance.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ferrari_planning
{
    namespace
    {
        Point inBodyFrame(const PlannerPose &pose, const Point &point)
        {
            const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
            const double dx = point.x - pose.x, dy = point.y - pose.y;
            return {c * dx + s * dy, -s * dx + c * dy};
        }
    }

    double bodyGap(const PlannerPose &pose, const std::vector<Point> &points, const BodyShape &body)
    {
        double nearest = std::numeric_limits<double>::infinity();
        for (const auto &point : points)
        {
            const Point local = inBodyFrame(pose, point);
            const double along = std::max({-body.rear - local.x, 0.0, local.x - body.front});
            const double across = std::max(std::abs(local.y) - 0.5 * body.width, 0.0);
            nearest = std::min(nearest, std::hypot(along, across));
        }
        return nearest;
    }

    int pointsInside(const PlannerPose &pose, const std::vector<Point> &points, const BodyShape &body)
    {
        return static_cast<int>(std::count_if(points.begin(), points.end(), [&](const Point &point)
                                              {
                                                  const Point local = inBodyFrame(pose, point);
                                                  return local.x > -body.rear && local.x < body.front && std::abs(local.y) < 0.5 * body.width; }));
    }

    size_t clearPrefix(const std::vector<PlannerPose> &path, const PlannerPose &car, const std::vector<Point> &points, const BodyShape &body, double margin)
    {
        const double keep = std::min(margin, bodyGap(car, points, body)) - 0.003;
        const int inside = pointsInside(car, points, body);
        size_t count = path.empty() ? 0 : 1;
        while (count < path.size() && bodyGap(path[count], points, body) >= keep && pointsInside(path[count], points, body) <= inside)
        {
            ++count;
        }
        return count;
    }
}
