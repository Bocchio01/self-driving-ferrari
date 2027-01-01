#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

#include <random>

#include "ferrari_planning/clearance.hpp"
#include "ferrari_planning/dubins.hpp"
#include "ferrari_planning/hybrid_astar.hpp"
#include "ferrari_planning/path_direction.hpp"
#include "ferrari_planning/reeds_shepp.hpp"

using namespace ferrari_planning;

namespace
{
    struct Box
    {
        double x0, y0, x1, y1;
    };

    CostGrid makeGrid(double size_x, double size_y, const std::vector<Box> &boxes, double origin_x = 0.0, double origin_y = 0.0, double inflate = 0.15)
    {
        CostGrid grid;
        grid.resolution = 0.05;
        grid.origin_x = origin_x;
        grid.origin_y = origin_y;
        grid.width = static_cast<int>(size_x / grid.resolution);
        grid.height = static_cast<int>(size_y / grid.resolution);
        grid.data.assign(static_cast<size_t>(grid.width) * grid.height, 0);
        for (int iy = 0; iy < grid.height; ++iy)
        {
            for (int ix = 0; ix < grid.width; ++ix)
            {
                const double x = origin_x + (ix + 0.5) * grid.resolution, y = origin_y + (iy + 0.5) * grid.resolution;
                for (const auto &b : boxes)
                {
                    const double dx = std::max({b.x0 - x, 0.0, x - b.x1});
                    const double dy = std::max({b.y0 - y, 0.0, y - b.y1});
                    const double d = std::hypot(dx, dy);
                    if (d <= inflate)
                    {
                        grid.data[static_cast<size_t>(iy) * grid.width + ix] = 100;
                    }
                    else if (d <= inflate + 0.25)
                    {
                        const int value = static_cast<int>(60.0 * (1.0 - (d - inflate) / 0.25));
                        auto &cell = grid.data[static_cast<size_t>(iy) * grid.width + ix];
                        cell = static_cast<int8_t>(std::max<int>(cell, value));
                    }
                }
            }
        }
        return grid;
    }

    double maxCurvature(const std::vector<PlannerPose> &path)
    {
        double worst = 0.0;
        for (size_t i = 2; i < path.size(); ++i)
        {
            const double ds = std::hypot(path[i].x - path[i - 2].x, path[i].y - path[i - 2].y);
            const double dyaw = std::abs(std::remainder(path[i].yaw - path[i - 2].yaw, 2.0 * M_PI));
            if (ds > 1e-6)
            {
                worst = std::max(worst, dyaw / ds);
            }
        }
        return worst;
    }

    bool collides(const CostGrid &grid, const std::vector<PlannerPose> &path, double lethal = 99.0)
    {
        for (const auto &p : path)
        {
            for (double offset : HybridAStarParams().footprint_offsets)
            {
                const int cost = grid.cost(p.x + std::cos(p.yaw) * offset, p.y + std::sin(p.yaw) * offset);
                if (cost < 0 || cost >= lethal)
                {
                    return true;
                }
            }
        }
        return false;
    }
}

TEST(HybridAStar, ReachesAGoalInFreeSpaceWithBoundedCurvature)
{
    const CostGrid grid = makeGrid(10.0, 10.0, {});
    const PlanResult result = planHybridAStar(grid, {1.0, 1.0, 0.0}, {8.0, 4.0, 0.0}, HybridAStarParams());

    ASSERT_TRUE(result.success);
    EXPECT_NEAR(result.path.front().x, 1.0, 1e-9);
    EXPECT_LT(std::hypot(result.path.back().x - 8.0, result.path.back().y - 4.0), 0.25);
    EXPECT_LT(maxCurvature(result.path), 1.0 / 0.6 + 0.4);
    EXPECT_FALSE(collides(grid, result.path));
}

TEST(HybridAStar, RoutesThroughTheGapOfAWall)
{
    const CostGrid grid = makeGrid(12.0, 10.0, {{5.8, 0.0, 6.2, 6.5}, {5.8, 8.5, 6.2, 10.0}});
    const PlanResult result = planHybridAStar(grid, {1.0, 2.0, 0.0}, {11.0, 2.0, 0.0}, HybridAStarParams());

    ASSERT_TRUE(result.success);
    bool crossed_in_gap = false;
    for (const auto &p : result.path)
    {
        if (std::abs(p.x - 6.0) < 0.1)
        {
            crossed_in_gap = p.y > 6.6 && p.y < 8.4;
        }
    }
    EXPECT_TRUE(crossed_in_gap);
    EXPECT_FALSE(collides(grid, result.path));
}

TEST(HybridAStar, TurnsAroundWhenTheGoalIsBehindTheVehicle)
{
    const CostGrid grid = makeGrid(12.0, 12.0, {});
    const PlanResult result = planHybridAStar(grid, {6.0, 6.0, 0.0}, {3.0, 6.0, 0.0}, HybridAStarParams());

    ASSERT_TRUE(result.success);
    EXPECT_GT(result.path.size() * 0.05, 3.5);
    EXPECT_LT(maxCurvature(result.path), 1.0 / 0.6 + 0.4);
}

TEST(HybridAStar, FailsForGoalsInsideObstaclesAndEnclosedGoals)
{
    const CostGrid blocked = makeGrid(10.0, 10.0, {{7.0, 3.0, 9.0, 5.0}});
    EXPECT_FALSE(planHybridAStar(blocked, {1.0, 1.0, 0.0}, {8.0, 4.0, 0.0}, HybridAStarParams()).success);

    const CostGrid enclosed = makeGrid(10.0, 10.0, {{6.0, 3.0, 6.3, 7.0}, {8.7, 3.0, 9.0, 7.0}, {6.0, 3.0, 9.0, 3.3}, {6.0, 6.7, 9.0, 7.0}});
    EXPECT_FALSE(planHybridAStar(enclosed, {1.0, 1.0, 0.0}, {7.5, 5.0, 0.0}, HybridAStarParams()).success);
}

TEST(Dubins, ReachesRandomGoalPosesExactlyWithMinimalRadius)
{
    std::mt19937 rng(4);
    std::uniform_real_distribution<double> position(-5.0, 5.0), angle(-M_PI, M_PI);
    int found = 0;
    for (int i = 0; i < 200; ++i)
    {
        const PlannerPose start{position(rng), position(rng), angle(rng)};
        const PlannerPose goal{position(rng), position(rng), angle(rng)};
        const auto path = shortestDubinsPath(start, goal, 0.6);
        ASSERT_TRUE(path.has_value());
        ++found;

        const auto samples = sampleDubinsPath(*path, start, 0.02);
        EXPECT_NEAR(samples.back().x, goal.x, 2e-3);
        EXPECT_NEAR(samples.back().y, goal.y, 2e-3);
        EXPECT_NEAR(std::remainder(samples.back().yaw - goal.yaw, 2.0 * M_PI), 0.0, 2e-3);
        EXPECT_GE(path->length(), std::hypot(goal.x - start.x, goal.y - start.y) - 1e-6);
        std::vector<PlannerPose> poses = {start};
        poses.insert(poses.end(), samples.begin(), samples.end());
        EXPECT_LT(maxCurvature(poses), 1.0 / 0.6 + 0.15);
    }
    EXPECT_EQ(found, 200);
}

TEST(Dubins, StraightGoalIsAStraightLine)
{
    const auto path = shortestDubinsPath({0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}, 0.6);
    ASSERT_TRUE(path.has_value());
    EXPECT_NEAR(path->length(), 3.0, 1e-6);
}

TEST(HybridAStar, ArrivesWithTheRequestedHeading)
{
    const CostGrid grid = makeGrid(14.0, 12.0, {{6.0, 4.0, 7.0, 8.0}});
    for (double goal_yaw : {M_PI / 2.0, -M_PI / 2.0, M_PI, 0.0})
    {
        const PlanResult result = planHybridAStar(grid, {2.0, 6.0, 0.0}, {10.0, 6.0, goal_yaw}, HybridAStarParams());

        ASSERT_TRUE(result.success) << "goal yaw " << goal_yaw;
        EXPECT_LT(std::hypot(result.path.back().x - 10.0, result.path.back().y - 6.0), 0.05);
        EXPECT_NEAR(std::remainder(result.path.back().yaw - goal_yaw, 2.0 * M_PI), 0.0, 0.02) << "goal yaw " << goal_yaw;
        EXPECT_FALSE(collides(grid, result.path));
        EXPECT_LT(maxCurvature(result.path), 1.0 / 0.6 + 0.4);
    }
}

namespace
{
    double shortestLength(const PlannerPose &a, const PlannerPose &b, double radius)
    {
        double best = 1.0e9;
        for (const auto &path : reedsSheppPaths(a, b, radius))
        {
            best = std::min(best, path.length());
        }
        return best;
    }

    double reverseLength(const std::vector<PlannerPose> &path)
    {
        double total = 0.0;
        for (size_t i = 1; i < path.size(); ++i)
        {
            if (motionDirection(path[i - 1], path[i]) < 0)
            {
                total += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);
            }
        }
        return total;
    }

    HybridAStarParams reverseParams()
    {
        HybridAStarParams params;
        params.allow_reverse = true;
        return params;
    }
}

TEST(ReedsShepp, EveryCandidateEndsExactlyOnTheGoal)
{
    std::mt19937 rng(11);
    std::uniform_real_distribution<double> position(-4.0, 4.0), angle(-M_PI, M_PI);
    for (int i = 0; i < 5000; ++i)
    {
        const PlannerPose a{position(rng), position(rng), angle(rng)}, b{position(rng), position(rng), angle(rng)};
        const auto paths = reedsSheppPaths(a, b, 0.8);
        ASSERT_FALSE(paths.empty());
        for (const auto &path : paths)
        {
            const auto poses = sampleReedsShepp(path, a, 0.05);
            const PlannerPose end = poses.empty() ? a : poses.back();
            ASSERT_NEAR(end.x, b.x, 1.0e-6);
            ASSERT_NEAR(end.y, b.y, 1.0e-6);
            ASSERT_NEAR(std::remainder(end.yaw - b.yaw, 2.0 * M_PI), 0.0, 1.0e-6);
        }
    }
}

TEST(ReedsShepp, ShortestPathIsSymmetricAndNotLongerThanDubins)
{
    std::mt19937 rng(12);
    std::uniform_real_distribution<double> position(-3.0, 3.0), angle(-M_PI, M_PI);
    for (int i = 0; i < 5000; ++i)
    {
        const PlannerPose a{position(rng), position(rng), angle(rng)}, b{position(rng), position(rng), angle(rng)};
        const double forward = shortestLength(a, b, 0.8);
        ASSERT_NEAR(forward, shortestLength(b, a, 0.8), 1.0e-6);
        const auto dubins = shortestDubinsPath(a, b, 0.8);
        ASSERT_TRUE(dubins.has_value());
        ASSERT_LE(forward, dubins->length() + 1.0e-6);
    }
}

TEST(HybridAStarReverse, BacksUpToAGoalBehind)
{
    const CostGrid grid = makeGrid(8.0, 4.0, {});
    const PlannerPose start{4.0, 2.0, 0.0}, goal{2.5, 2.0, 0.0};
    const auto result = planHybridAStar(grid, start, goal, reverseParams());
    ASSERT_TRUE(result.success);
    EXPECT_NEAR(reverseLength(result.path), 1.5, 0.05);
    EXPECT_EQ(segmentEnds(result.path).size(), 1u);
    EXPECT_NEAR(result.path.back().x, goal.x, 0.01);
}

TEST(HybridAStarReverse, ManoeuvresWhereForwardOnlyCannot)
{
    const CostGrid grid = makeGrid(6.0, 2.0, {}, 0.0, 0.0, 0.15);
    CostGrid walled = grid;
    for (int ix = 0; ix < walled.width; ++ix)
    {
        for (int iy = 0; iy < walled.height; ++iy)
        {
            const double y = (iy + 0.5) * walled.resolution;
            if (y < 0.25 || y > 1.45)
            {
                walled.data[static_cast<size_t>(iy) * walled.width + ix] = 100;
            }
        }
    }
    const PlannerPose start{2.0, 0.85, 0.0}, goal{2.0, 0.85, M_PI};
    EXPECT_FALSE(planHybridAStar(walled, start, goal, HybridAStarParams{}).exact);
    const auto result = planHybridAStar(walled, start, goal, reverseParams());
    ASSERT_TRUE(result.exact);
    EXPECT_GT(reverseLength(result.path), 0.1);
    EXPECT_GT(segmentEnds(result.path).size(), 1u);
    EXPECT_FALSE(collides(walled, result.path));
    EXPECT_LT(std::abs(std::remainder(result.path.back().yaw - goal.yaw, 2.0 * M_PI)), 0.26);
}

TEST(HybridAStarReverse, StaysForwardWhenForwardIsBest)
{
    const CostGrid grid = makeGrid(8.0, 4.0, {});
    const PlannerPose start{1.0, 2.0, 0.0}, goal{6.0, 2.5, 0.0};
    const auto result = planHybridAStar(grid, start, goal, reverseParams());
    ASSERT_TRUE(result.success);
    EXPECT_LT(reverseLength(result.path), 0.01);
}

TEST(HybridAStar, AimsAtTheNearestFreePoseWhenTheGoalTouchesAWall)
{
    const HybridAStarParams params = reverseParams();
    const CostGrid grid = makeGrid(6.0, 4.0, {{4.0, 0.0, 4.5, 4.0}}, 0.0, 0.0, 0.10);
    const PlannerPose start{1.0, 2.0, 0.0}, goal{3.95, 2.0, 0.0};

    const auto target = nearestFreePose(grid, goal, start, params);
    ASSERT_TRUE(target.has_value());
    EXPECT_NEAR(target->y, goal.y, 0.05);
    EXPECT_GT(4.0 - (target->x + 0.307), 0.0);
    EXPECT_LT(4.0 - (target->x + 0.307), 0.10);
    EXPECT_TRUE(planHybridAStar(grid, start, *target, params).success);
}

TEST(HybridAStar, KeepsAFreeGoalAndGivesUpFarInsideAnObstacle)
{
    const CostGrid grid = makeGrid(6.0, 6.0, {{2.0, 2.0, 4.0, 4.0}});
    const HybridAStarParams params;

    const auto free_goal = nearestFreePose(grid, {1.0, 1.0, 0.0}, {0.5, 0.5, 0.0}, params);
    ASSERT_TRUE(free_goal.has_value());
    EXPECT_DOUBLE_EQ(free_goal->x, 1.0);
    EXPECT_FALSE(nearestFreePose(grid, {3.0, 3.0, 0.0}, {0.5, 0.5, 0.0}, params).has_value());
}

TEST(HybridAStar, DoesNotMoveTheGoalBehindAWall)
{
    CostGrid grid = makeGrid(6.0, 4.0, {});
    for (int iy = 0; iy < grid.height; ++iy)
    {
        for (int ix = 0; ix < grid.width; ++ix)
        {
            const double distance = std::hypot((ix + 0.5) * grid.resolution - 4.025, std::max((iy + 0.5) * grid.resolution - 3.0, 0.0));
            grid.data[static_cast<size_t>(iy) * grid.width + ix] = distance < 0.01 ? 100 : (distance <= 0.101 ? 99 : 0);
        }
    }

    const auto target = nearestFreePose(grid, {4.1, 1.0, 0.0}, {1.0, 1.0, 0.0}, HybridAStarParams());

    ASSERT_TRUE(target.has_value());
    EXPECT_LT(target->x, 4.0);
}

TEST(HybridAStarReverse, DoesNotDriveThroughAnObstacleJustAheadOfTheStart)
{
    const CostGrid grid = makeGrid(6.0, 4.0, {{1.56, 1.99, 1.57, 2.01}}, 0.0, 0.0, 0.05);
    const PlannerPose start{1.25, 2.0, 0.0};
    const PlannerPose goal{4.0, 2.0, 0.0};
    ASSERT_FALSE(collides(grid, {start}));

    HybridAStarParams params;
    params.allow_reverse = true;
    const PlanResult result = planHybridAStar(grid, start, goal, params);

    ASSERT_TRUE(result.success);
    EXPECT_FALSE(collides(grid, result.path));
}

namespace
{
    CostGrid costmapOf(double size_x, double size_y, const std::vector<Box> &boxes, double origin_x, double origin_y)
    {
        CostGrid grid = makeGrid(size_x, size_y, {}, origin_x, origin_y);
        for (int iy = 0; iy < grid.height; ++iy)
        {
            for (int ix = 0; ix < grid.width; ++ix)
            {
                const double x = origin_x + (ix + 0.5) * grid.resolution, y = origin_y + (iy + 0.5) * grid.resolution;
                double d = 1.0e9;
                for (const auto &b : boxes)
                {
                    d = std::min(d, std::hypot(std::max({b.x0 - x, 0.0, x - b.x1}), std::max({b.y0 - y, 0.0, y - b.y1})));
                }
                const double closeness = (0.20 - d) / 0.115;
                grid.data[static_cast<size_t>(iy) * grid.width + ix] = d <= 0.0 ? 100 : d <= 0.086 ? 99 : d < 0.20 ? static_cast<int8_t>(std::lround(98.0 * closeness * closeness)) : 0;
            }
        }
        return grid;
    }

    std::vector<PlannerPose> straightPath(double from, double to, double y = 0.0, double drift = 0.0)
    {
        std::vector<PlannerPose> path;
        for (int i = 0; from + 0.1 * i <= to + 1.0e-9; ++i)
        {
            path.push_back({from + 0.1 * i, y + drift * 0.1 * i, 0.0});
        }
        return path;
    }

    std::vector<Point> wall(double x0, double y0, double x1, double y1)
    {
        std::vector<Point> points;
        const int count = static_cast<int>(std::ceil(std::hypot(x1 - x0, y1 - y0) / 0.01));
        for (int i = 0; i <= count; ++i)
        {
            points.push_back({x0 + (x1 - x0) * i / count, y0 + (y1 - y0) * i / count});
        }
        return points;
    }
}

TEST(Clearance, MeasuresFromTheBody)
{
    const BodyShape body;

    EXPECT_NEAR(bodyGap({0.0, 0.0, 0.0}, {{0.407, 0.0}}, body), 0.1, 1.0e-9);
    EXPECT_NEAR(bodyGap({0.0, 0.0, 0.0}, {{0.0, 0.135}}, body), 0.05, 1.0e-9);
    EXPECT_EQ(pointsInside({0.0, 0.0, 0.0}, {{0.1, 0.0}, {0.5, 0.0}}, body), 1);
}

TEST(Clearance, StopsBeforeAnObstacle)
{
    const BodyShape body;
    const auto path = straightPath(0.0, 2.0);

    const size_t count = clearPrefix(path, path.front(), wall(1.0, -0.5, 1.0, 0.5), body, 0.02);

    ASSERT_GT(count, 0u);
    ASSERT_LT(count, path.size());
    const double bumper = path[count - 1].x + body.front;
    EXPECT_LE(bumper, 1.0 - 0.017);
    EXPECT_GT(bumper, 1.0 - 0.017 - 0.1 - 1.0e-9);
}

TEST(Clearance, KeepsTheMarginWhenEnteringANarrowPassage)
{
    const BodyShape body;
    const auto path = straightPath(0.0, 2.0);
    auto passage = wall(1.0, 0.115, 2.0, 0.115);
    const auto other = wall(1.0, -0.115, 2.0, -0.115);
    passage.insert(passage.end(), other.begin(), other.end());
    EXPECT_EQ(clearPrefix(path, path.front(), passage, body, 0.02), path.size());

    auto narrow = wall(1.0, 0.095, 2.0, 0.095);
    const auto lower = wall(1.0, -0.095, 2.0, -0.095);
    narrow.insert(narrow.end(), lower.begin(), lower.end());
    EXPECT_LT(clearPrefix(path, path.front(), narrow, body, 0.02), path.size());
}

TEST(Clearance, MovesAwayFromAWallItIsAlmostTouchingButNotTowardsIt)
{
    const BodyShape body;
    const auto side = wall(-0.5, -0.09, 2.0, -0.09);

    const auto away = straightPath(0.0, 0.5, 0.0, 0.05);
    EXPECT_EQ(clearPrefix(away, away.front(), side, body, 0.02), away.size());

    const auto towards = straightPath(0.0, 0.5, 0.0, -0.05);
    EXPECT_EQ(clearPrefix(towards, towards.front(), side, body, 0.02), 1u);
}

TEST(HybridAStar, DoesNotGetCloserToAWallWhenItStartsTooCloseToIt)
{
    const CostGrid grid = costmapOf(8.0, 4.0, {{0.0, 0.0, 8.0, 0.5}}, 0.0, 0.0);
    const PlannerPose start{2.0, 0.57, 0.2};
    ASSERT_TRUE(collides(grid, {start}));

    const auto result = planHybridAStar(grid, start, {5.0, 2.0, 0.0}, reverseParams());

    ASSERT_TRUE(result.success);
    for (const auto &pose : result.path)
    {
        EXPECT_GT(pose.y, start.y - 0.03);
    }
}

TEST(HybridAStar, ReachesThePointWhenTheHeadingIsImpossible)
{
    const CostGrid grid = costmapOf(6.0, 2.0, {{0.0, 0.0, 6.0, 0.7}, {0.0, 1.3, 6.0, 2.0}}, 0.0, 0.0);

    const auto result = planHybridAStar(grid, {1.0, 1.0, 0.0}, {3.0, 1.0, M_PI}, reverseParams());

    ASSERT_TRUE(result.success);
    EXPECT_FALSE(result.exact);
    EXPECT_LT(std::hypot(result.path.back().x - 3.0, result.path.back().y - 1.0), reverseParams().fallback_radius + 0.01);
    EXPECT_FALSE(collides(grid, result.path));
}

TEST(HybridAStar, SteersItsCornersClearOfAWall)
{
    const CostGrid grid = costmapOf(4.0, 2.0, {{1.96, 1.11, 2.04, 1.14}}, 0.0, 0.0);
    const HybridAStarParams params = reverseParams();

    const auto result = planHybridAStar(grid, {1.0, 1.02, 0.0}, {3.0, 1.02, 0.0}, params);

    ASSERT_TRUE(result.success);
    for (const auto &pose : result.path)
    {
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
        for (double x : {-params.body.rear, params.body.front})
        {
            for (double y : {-0.5 * params.body.width, 0.5 * params.body.width})
            {
                EXPECT_LT(grid.cost(pose.x + c * x - s * y, pose.y + s * x + c * y), 100);
            }
        }
    }
}

