#include "ferrari_planning/hybrid_astar.hpp"

#include "ferrari_planning/clearance.hpp"
#include "ferrari_planning/dubins.hpp"
#include "ferrari_planning/path_direction.hpp"
#include "ferrari_planning/reeds_shepp.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>

namespace ferrari_planning
{
    namespace
    {
        double normalize(double angle)
        {
            return std::remainder(angle, 2.0 * M_PI);
        }

        std::vector<Point> occupiedAround(const CostGrid &grid, const PlannerPose &pose, double radius)
        {
            constexpr int occupied = 100;
            std::vector<Point> points;
            int cx, cy;
            grid.toCell(pose.x, pose.y, cx, cy);
            const int reach = static_cast<int>(std::ceil(radius / grid.resolution));
            for (int iy = std::max(cy - reach, 0); iy <= std::min(cy + reach, grid.height - 1); ++iy)
            {
                for (int ix = std::max(cx - reach, 0); ix <= std::min(cx + reach, grid.width - 1); ++ix)
                {
                    if (grid.data[static_cast<size_t>(iy) * grid.width + ix] >= occupied)
                    {
                        points.push_back({grid.origin_x + (ix + 0.5) * grid.resolution, grid.origin_y + (iy + 0.5) * grid.resolution});
                    }
                }
            }
            return points;
        }

        std::vector<float> distanceToGoal(const CostGrid &grid, const PlannerPose &goal, const HybridAStarParams &params)
        {
            const size_t total = static_cast<size_t>(grid.width) * grid.height;
            std::vector<float> distance(total, std::numeric_limits<float>::infinity());
            int gx, gy;
            if (!grid.toCell(goal.x, goal.y, gx, gy))
            {
                return distance;
            }

            using Entry = std::pair<float, int>;
            std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
            distance[static_cast<size_t>(gy) * grid.width + gx] = 0.0f;
            open.emplace(0.0f, gy * grid.width + gx);

            while (!open.empty())
            {
                const auto [d, index] = open.top();
                open.pop();
                if (d > distance[index])
                {
                    continue;
                }
                const int x = index % grid.width, y = index / grid.width;
                for (int dy = -1; dy <= 1; ++dy)
                {
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        if (dx == 0 && dy == 0)
                        {
                            continue;
                        }
                        const int nx = x + dx, ny = y + dy;
                        if (nx < 0 || ny < 0 || nx >= grid.width || ny >= grid.height)
                        {
                            continue;
                        }
                        const int cost = grid.data[static_cast<size_t>(ny) * grid.width + nx];
                        if (cost >= params.lethal_threshold)
                        {
                            continue;
                        }
                        const float step = static_cast<float>(grid.resolution * ((dx != 0 && dy != 0) ? M_SQRT2 : 1.0) * (1.0 + params.cost_weight * std::max(cost, 0) / 100.0));
                        const int next = ny * grid.width + nx;
                        if (d + step < distance[next])
                        {
                            distance[next] = d + step;
                            open.emplace(d + step, next);
                        }
                    }
                }
            }
            return distance;
        }

        struct Node
        {
            PlannerPose pose;
            double g;
            int parent;
            double curvature;
            int direction;
            double length = 0.0;
        };

        long long stateKey(const PlannerPose &pose, int direction, const HybridAStarParams &params)
        {
            const long long ix = static_cast<long long>(std::floor(pose.x / params.xy_resolution));
            const long long iy = static_cast<long long>(std::floor(pose.y / params.xy_resolution));
            long long it = static_cast<long long>(std::floor((normalize(pose.yaw) + M_PI) / (2.0 * M_PI) * params.yaw_bins));
            it = std::clamp<long long>(it, 0, params.yaw_bins - 1);
            return (((ix + 100000) * 200003LL + (iy + 100000)) * 128LL + it) * 2LL + (direction < 0 ? 1 : 0);
        }

        double travelCost(const CostGrid &grid, const PlannerPose &pose, double distance, double curvature, int direction, const HybridAStarParams &params)
        {
            const int cell_cost = std::max(grid.cost(pose.x, pose.y), 0);
            const double base = distance * (1.0 + params.cost_weight * cell_cost / 100.0) * (direction < 0 ? params.reverse_penalty : 1.0);
            return base + params.steer_penalty * std::abs(curvature) * distance;
        }

        bool cornerTouches(const CostGrid &grid, const PlannerPose &pose, const HybridAStarParams &params)
        {
            constexpr int occupied = 100;
            const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
            for (double x : {-params.body.rear, params.body.front})
            {
                for (double y : {-0.5 * params.body.width, 0.5 * params.body.width})
                {
                    if (grid.cost(pose.x + c * x - s * y, pose.y + s * x + c * y) >= occupied)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        struct Shot
        {
            double cost = std::numeric_limits<double>::infinity();
            std::vector<PlannerPose> poses;
        };

        bool shotCost(const CostGrid &grid, const PlannerPose &from, const std::vector<PlannerPose> &poses, int direction, double radius, const HybridAStarParams &params, double &cost)
        {
            cost = 0.0;
            PlannerPose previous = from;
            for (const auto &pose : poses)
            {
                if (footprintCollides(grid, pose, params))
                {
                    return false;
                }
                const double distance = std::hypot(pose.x - previous.x, pose.y - previous.y);
                if (distance > 1.0e-4)
                {
                    const int next = motionDirection(previous, pose);
                    const double curvature = std::abs(normalize(pose.yaw - previous.yaw)) > 1.0e-6 ? 1.0 / radius : 0.0;
                    cost += travelCost(grid, pose, distance, curvature, next, params) + (cornerTouches(grid, pose, params) ? params.corner_penalty * distance : 0.0);
                    if (direction != 0 && next != direction)
                    {
                        cost += params.switch_penalty;
                    }
                    direction = next;
                }
                previous = pose;
            }
            return true;
        }

        Shot bestShot(const CostGrid &grid, const PlannerPose &from, int direction, const PlannerPose &goal, double radius, const HybridAStarParams &params)
        {
            Shot best;
            if (const auto dubins = shortestDubinsPath(from, goal, radius))
            {
                auto poses = sampleDubinsPath(*dubins, from, params.output_spacing);
                double cost;
                if (shotCost(grid, from, poses, direction, radius, params, cost))
                {
                    best = {cost, std::move(poses)};
                }
            }

            std::vector<std::pair<double, ReedsSheppPath>> candidates;
            for (const auto &path : reedsSheppPaths(from, goal, radius))
            {
                double bound = 0.0;
                for (int i = 0; i < path.count; ++i)
                {
                    bound += std::abs(path.segments[i]) * radius * (path.segments[i] < 0.0 ? params.reverse_penalty : 1.0);
                }
                candidates.emplace_back(bound, path);
            }
            std::sort(candidates.begin(), candidates.end(), [](const auto &a, const auto &b)
                      { return a.first < b.first; });
            for (const auto &[bound, path] : candidates)
            {
                if (bound >= best.cost)
                {
                    break;
                }
                auto poses = sampleReedsShepp(path, from, params.output_spacing);
                double cost;
                if (!poses.empty() && shotCost(grid, from, poses, direction, radius, params, cost) && cost < best.cost)
                {
                    best = {cost, std::move(poses)};
                }
            }
            return best;
        }
    }

    bool footprintCollides(const CostGrid &grid, const PlannerPose &pose, const HybridAStarParams &params)
    {
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        for (double offset : params.footprint_offsets)
        {
            const int cost = grid.cost(pose.x + c * offset, pose.y + s * offset);
            if (cost < 0 || cost >= params.lethal_threshold)
            {
                return true;
            }
        }
        return false;
    }

    std::optional<PlannerPose> nearestFreePose(const CostGrid &grid, const PlannerPose &goal, const PlannerPose &start, const HybridAStarParams &params)
    {
        if (!grid.valid())
        {
            return std::nullopt;
        }
        if (!footprintCollides(grid, goal, params))
        {
            return goal;
        }

        HybridAStarParams reach = params;
        if (grid.cost(start.x, start.y) >= params.lethal_threshold)
        {
            reach.lethal_threshold = 100.0;
        }
        const std::vector<float> from_start = distanceToGoal(grid, start, reach);

        struct Candidate
        {
            int ring;
            float distance;
            PlannerPose pose;
        };
        std::vector<Candidate> candidates;
        float closest = std::numeric_limits<float>::infinity();
        const double spacing = 0.5 * grid.resolution;
        for (int ring = 1; ring * spacing <= params.goal_search_radius + 1e-9; ++ring)
        {
            const double radius = ring * spacing;
            const int samples = std::max(8, static_cast<int>(std::ceil(2.0 * M_PI * radius / spacing)));
            for (int i = 0; i < samples; ++i)
            {
                const double angle = goal.yaw + 2.0 * M_PI * i / samples;
                const PlannerPose pose{goal.x + radius * std::cos(angle), goal.y + radius * std::sin(angle), goal.yaw};
                int ix, iy;
                if (!grid.toCell(pose.x, pose.y, ix, iy))
                {
                    continue;
                }
                const float distance = from_start[static_cast<size_t>(iy) * grid.width + ix];
                if (std::isfinite(distance) && !footprintCollides(grid, pose, params))
                {
                    candidates.push_back({ring, distance, pose});
                    closest = std::min(closest, distance);
                }
            }
        }

        const Candidate *best = nullptr;
        for (const auto &candidate : candidates)
        {
            if (candidate.distance > closest + 2.0 * params.goal_search_radius)
            {
                continue;
            }
            if (!best || candidate.ring < best->ring || (candidate.ring == best->ring && candidate.distance < best->distance))
            {
                best = &candidate;
            }
        }
        if (!best)
        {
            return std::nullopt;
        }
        return best->pose;
    }

    PlanResult planHybridAStar(const CostGrid &grid, const PlannerPose &start, const PlannerPose &goal, const HybridAStarParams &params)
    {
        PlanResult result;
        if (!grid.valid() || footprintCollides(grid, goal, params))
        {
            return result;
        }

        const std::vector<float> h_field = distanceToGoal(grid, goal, params);
        auto heuristic = [&](const PlannerPose &p)
        {
            int ix, iy;
            if (!grid.toCell(p.x, p.y, ix, iy))
            {
                return std::numeric_limits<double>::infinity();
            }
            return static_cast<double>(h_field[static_cast<size_t>(iy) * grid.width + ix]);
        };

        const bool start_collides = footprintCollides(grid, start, params);
        const std::vector<Point> around_start = occupiedAround(grid, start, params.escape_radius + params.body.front);
        const double start_gap = bodyGap(start, around_start, params.body);
        const int start_inside = pointsInside(start, around_start, params.body);
        auto escaping = [&](const PlannerPose &p)
        {
            return start_collides && std::hypot(p.x - start.x, p.y - start.y) < params.escape_radius;
        };
        auto estimate = [&](const PlannerPose &p)
        {
            const double h = heuristic(p);
            if (std::isfinite(h) || !escaping(p))
            {
                return h;
            }
            return std::hypot(goal.x - p.x, goal.y - p.y);
        };
        auto drive = [&](const PlannerPose &from, double kappa, double distance) -> std::optional<double>
        {
            const int checks = std::max(1, static_cast<int>(std::ceil(std::abs(distance) / params.output_spacing - 1.0e-6)));
            int touching = 0;
            for (int i = 1; i <= checks; ++i)
            {
                const PlannerPose pose = advanceArc(from, kappa, distance * i / checks);
                if (footprintCollides(grid, pose, params) && !(escaping(pose) && bodyGap(pose, around_start, params.body) >= start_gap - 0.005 && pointsInside(pose, around_start, params.body) <= start_inside))
                {
                    return std::nullopt;
                }
                touching += cornerTouches(grid, pose, params) ? 1 : 0;
            }
            return std::abs(distance) * touching / checks;
        };

        std::vector<double> curvatures;
        const int n = params.steering_samples_per_side;
        for (int i = -n; i <= n; ++i)
        {
            curvatures.push_back(std::tan(params.max_steering_angle * params.steering_margin * i / std::max(n, 1)) / params.wheelbase);
        }

        std::vector<Node> nodes;
        nodes.push_back({start, 0.0, -1, 0.0, 0});
        using Entry = std::pair<double, int>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
        std::unordered_map<long long, double> best;
        open.emplace(params.heuristic_weight * std::max(estimate(start), 0.0), 0);
        best[stateKey(start, 0, params)] = 0.0;

        const double radius = params.wheelbase / std::tan(params.max_steering_angle * params.steering_margin);
        auto pathTo = [&](int index)
        {
            std::vector<int> chain;
            for (int i = index; i >= 0; i = nodes[i].parent)
            {
                chain.push_back(i);
            }
            std::reverse(chain.begin(), chain.end());

            std::vector<PlannerPose> path{nodes[chain.front()].pose};
            for (size_t i = 1; i < chain.size(); ++i)
            {
                const Node &node = nodes[chain[i]];
                const int pieces = std::max(1, static_cast<int>(std::ceil(node.length / params.output_spacing - 1.0e-6)));
                for (int k = 1; k <= pieces; ++k)
                {
                    path.push_back(advanceArc(nodes[node.parent].pose, node.curvature, node.direction * node.length * k / pieces));
                }
            }
            return path;
        };

        const std::vector<int> directions = params.allow_reverse ? std::vector<int>{1, -1} : std::vector<int>{1};
        double best_total = std::numeric_limits<double>::infinity();
        int best_node = -1;
        std::vector<PlannerPose> best_tail;
        int expansions_left = params.shot_extra_expansions;
        int fallback_node = -1;
        double fallback_score = std::numeric_limits<double>::infinity();
        int fallback_left = params.fallback_expansions;

        while (!open.empty() && result.expansions < params.max_expansions)
        {
            if (open.top().first >= best_total || (best_node >= 0 && expansions_left-- <= 0))
            {
                break;
            }
            const int index = open.top().second;
            open.pop();
            const Node current = nodes[index];
            if (current.g > best[stateKey(current.pose, current.direction, params)] + 1e-9)
            {
                continue;
            }
            ++result.expansions;

            const double to_goal = std::hypot(current.pose.x - goal.x, current.pose.y - goal.y);
            const bool yaw_ok = !params.use_goal_yaw || std::abs(normalize(current.pose.yaw - goal.yaw)) <= params.goal_yaw_tolerance;
            if (to_goal <= params.goal_tolerance && yaw_ok && current.g < best_total)
            {
                best_total = current.g;
                best_node = index;
                best_tail.clear();
                if (!params.allow_reverse)
                {
                    break;
                }
                continue;
            }

            const double score = current.g + params.fallback_heading_weight * std::abs(normalize(current.pose.yaw - goal.yaw));
            if (to_goal <= params.fallback_radius && score < fallback_score)
            {
                fallback_score = score;
                fallback_node = index;
            }

            const bool shot_due = to_goal <= params.shot_always_distance || result.expansions % params.shot_interval == 1;
            if (params.use_goal_yaw && to_goal <= params.shot_distance && shot_due)
            {
                if (params.allow_reverse)
                {
                    Shot shot = bestShot(grid, current.pose, current.direction, goal, radius, params);
                    if (current.g + shot.cost < best_total)
                    {
                        best_total = current.g + shot.cost;
                        best_node = index;
                        best_tail = std::move(shot.poses);
                    }
                }
                else if (const auto dubins = shortestDubinsPath(current.pose, goal, radius))
                {
                    const auto shot = sampleDubinsPath(*dubins, current.pose, params.output_spacing);
                    if (std::none_of(shot.begin(), shot.end(), [&](const PlannerPose &pose)
                                     { return footprintCollides(grid, pose, params); }))
                    {
                        best_node = index;
                        best_tail = shot;
                        break;
                    }
                }
            }

            for (int direction : directions)
            {
                for (double kappa : curvatures)
                {
                    for (double length : {params.step, params.short_step})
                    {
                        const auto scraped = drive(current.pose, kappa, direction * length);
                        if (!scraped)
                        {
                            continue;
                        }

                        const PlannerPose next = advanceArc(current.pose, kappa, direction * length);
                        const bool switched = current.direction != 0 && direction != current.direction;
                        const double g = current.g + travelCost(grid, next, length, kappa, direction, params) +
                                         params.steer_change_penalty * std::abs(kappa - current.curvature) * length + params.corner_penalty * *scraped +
                                         (switched ? params.switch_penalty : 0.0);
                        const long long key = stateKey(next, direction, params);
                        const auto found = best.find(key);
                        const double h = estimate(next);
                        if ((found == best.end() || found->second > g) && std::isfinite(h))
                        {
                            best[key] = g;
                            nodes.push_back({next, g, index, kappa, direction, length});
                            open.emplace(g + params.heuristic_weight * h, static_cast<int>(nodes.size()) - 1);
                        }
                        break;
                    }
                }
            }

            if (fallback_node >= 0 && best_node < 0 && fallback_left-- <= 0)
            {
                break;
            }
        }

        if (best_node < 0 && fallback_node < 0)
        {
            return result;
        }

        result.exact = best_node >= 0;
        result.path = pathTo(result.exact ? best_node : fallback_node);
        if (result.exact)
        {
            result.path.insert(result.path.end(), best_tail.begin(), best_tail.end());
        }
        result.success = true;
        return result;
    }
}
