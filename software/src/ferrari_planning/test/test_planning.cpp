#include <algorithm>
#include <cmath>

#include <gtest/gtest.h>

#include <random>

#include "ferrari_planning/avoidance.hpp"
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

namespace
{
    std::vector<PlannerPose> straightBase(double length, double spacing = 0.05)
    {
        std::vector<PlannerPose> base;
        for (double x = 0.0; x <= length + 1e-9; x += spacing)
        {
            base.push_back({x, 0.0, 0.0});
        }
        return base;
    }

    CostGrid centeredGrid(const std::vector<Box> &boxes)
    {
        return makeGrid(12.0, 6.0, boxes, -1.0, -3.0, 0.12);
    }
}

TEST(Avoidance, KeepsTheBasePathWhenFree)
{
    const auto result = planAvoidance(straightBase(5.0), centeredGrid({}), AvoidanceParams(), 0.0, 0.0);

    ASSERT_TRUE(result.feasible);
    EXPECT_DOUBLE_EQ(result.offset, 0.0);
    EXPECT_NEAR(result.path[40].y, 0.0, 1e-9);
}

TEST(Avoidance, SwervesAroundAnObstacleOnThePath)
{
    const CostGrid grid = centeredGrid({{2.4, -0.15, 2.8, 0.15}});
    const auto result = planAvoidance(straightBase(5.0), grid, AvoidanceParams(), 0.0, 0.0);

    ASSERT_TRUE(result.feasible);
    EXPECT_GE(std::abs(result.offset), 0.3);
    EXPECT_FALSE(collides(grid, result.path));
    EXPECT_NEAR(result.path.front().y, 0.0, 1e-6);
    EXPECT_NEAR(result.path.back().y, 0.0, 1e-6);
    EXPECT_LT(maxCurvature(result.path), 1.0 / 0.6);
}

TEST(Avoidance, KeepsTheSideChosenBefore)
{
    const CostGrid grid = centeredGrid({{2.4, -0.15, 2.8, 0.15}});
    AvoidanceParams params;
    const auto left = planAvoidance(straightBase(5.0), grid, params, 0.0, 0.4);
    const auto right = planAvoidance(straightBase(5.0), grid, params, 0.0, -0.4);

    ASSERT_TRUE(left.feasible);
    ASSERT_TRUE(right.feasible);
    EXPECT_GT(left.offset, 0.0);
    EXPECT_LT(right.offset, 0.0);
}

TEST(Avoidance, ReportsInfeasibleWhenTheCorridorIsBlocked)
{
    const CostGrid grid = centeredGrid({{2.4, -2.9, 2.8, 2.9}});
    const auto result = planAvoidance(straightBase(5.0), grid, AvoidanceParams(), 0.0, 0.0);

    EXPECT_FALSE(result.feasible);
    EXPECT_TRUE(result.path.empty());
}

TEST(Avoidance, BlendsFromTheCurrentLateralOffset)
{
    const auto result = planAvoidance(straightBase(5.0), centeredGrid({}), AvoidanceParams(), 0.3, 0.0);

    ASSERT_TRUE(result.feasible);
    EXPECT_NEAR(result.path.front().y, 0.3, 1e-6);
    EXPECT_NEAR(result.path[60].y, 0.0, 0.02);
}

TEST(Avoidance, FindsTheFirstCollidingPoseOnAPath)
{
    const CostGrid grid = centeredGrid({{2.4, -0.15, 2.8, 0.15}});
    const auto base = straightBase(5.0);

    const size_t index = firstCollisionIndex(base, grid, AvoidanceParams());

    ASSERT_LT(index, base.size());
    EXPECT_NEAR(base[index].x, 2.4 - 0.12 - AvoidanceParams().footprint_offsets.back(), 0.1);
    EXPECT_EQ(firstCollisionIndex(base, centeredGrid({}), AvoidanceParams()), base.size());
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

TEST(Avoidance, MaxPathCostIsZeroInFreeSpaceAndLethalOnObstacles)
{
    EXPECT_EQ(maxPathCost(straightBase(5.0), centeredGrid({}), AvoidanceParams()), 0);
    EXPECT_GE(maxPathCost(straightBase(5.0), centeredGrid({{2.4, -0.15, 2.8, 0.15}}), AvoidanceParams()), 99);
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
    EXPECT_FALSE(planHybridAStar(walled, start, goal, HybridAStarParams{}).success);
    const auto result = planHybridAStar(walled, start, goal, reverseParams());
    ASSERT_TRUE(result.success);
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

TEST(Avoidance, KeepsTheHeadingWhenSwervingInReverse)
{
    const CostGrid grid = makeGrid(6.0, 3.0, {{2.0, 1.4, 2.2, 1.6}}, 0.0, 0.0, 0.1);
    std::vector<PlannerPose> base;
    for (int i = 0; i <= 30; ++i)
    {
        base.push_back({3.5 - 0.1 * i, 1.5, 0.0});
    }
    const auto result = planAvoidance(base, grid, AvoidanceParams{}, 0.0, 0.0);
    ASSERT_TRUE(result.feasible);
    EXPECT_NE(result.offset, 0.0);
    for (const auto &pose : result.path)
    {
        EXPECT_LT(std::abs(pose.yaw), 1.2);
    }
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

TEST(HybridAStar, LeavesAStartInsideTheMarginOfAnObstacle)
{
    const CostGrid grid = makeGrid(8.0, 4.0, {{0.0, 0.0, 8.0, 0.5}}, 0.0, 0.0, 0.10);

    const auto result = planHybridAStar(grid, {2.0, 0.57, 0.2}, {5.0, 2.0, 0.0}, reverseParams());

    EXPECT_TRUE(result.success);
}

TEST(Avoidance, ToleratesACollisionOnlyWhenThePathLeavesIt)
{
    const CostGrid grid = centeredGrid({{-0.6, -0.5, -0.05, 0.5}});
    const auto leaving = straightBase(2.0);
    EXPECT_EQ(firstCollisionIndex(leaving, grid, AvoidanceParams()), leaving.size());

    const CostGrid wall = centeredGrid({{0.3, -0.5, 1.5, 0.5}});
    EXPECT_EQ(firstCollisionIndex(leaving, wall, AvoidanceParams()), 0u);
}

TEST(Avoidance, RejectsASwerveTheCarCannotSteer)
{
    const CostGrid grid = centeredGrid({{0.72, -0.02, 0.76, 0.02}});
    AvoidanceParams unlimited;
    unlimited.max_curvature = 1e9;
    EXPECT_TRUE(planAvoidance(straightBase(0.4, 0.1), grid, unlimited, 0.0, 0.0).feasible);
    EXPECT_FALSE(planAvoidance(straightBase(0.4, 0.1), grid, AvoidanceParams(), 0.0, 0.0).feasible);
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

TEST(PlanningMargin, WidensObstaclesAwayFromTheKeptPoses)
{
    const CostGrid grid = makeGrid(6.0, 4.0, {{3.0, 0.0, 3.2, 1.6}}, 0.0, 0.0, 0.10);
    const HybridAStarParams params;
    ASSERT_LT(grid.cost(2.875, 0.525), 99);

    EXPECT_GE(withMargin(grid, 0.05, {}, params).cost(2.875, 0.525), 99);
    EXPECT_EQ(withMargin(grid, 0.05, {{1.0, 2.0, 0.0}}, params).data, withMargin(grid, 0.05, {}, params).data);
}

TEST(PlanningMargin, DropsTheMarginAroundAStartThatIsAlreadyInsideIt)
{
    const CostGrid grid = makeGrid(6.0, 4.0, {{3.0, 0.0, 3.2, 1.6}}, 0.0, 0.0, 0.10);
    const HybridAStarParams params;
    const PlannerPose beside{2.875, 0.525, -M_PI / 2.0};
    ASSERT_FALSE(collides(grid, {beside}));

    const CostGrid wide = withMargin(grid, 0.05, {beside}, params);

    EXPECT_FALSE(collides(wide, {beside}));
    EXPECT_GE(wide.cost(2.875, 1.575), 99);
}
