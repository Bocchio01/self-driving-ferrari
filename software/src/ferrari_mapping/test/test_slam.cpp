#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "ferrari_mapping/pose_graph.hpp"
#include "ferrari_mapping/slam_core.hpp"

using namespace ferrari_mapping;

namespace
{
    struct Segment
    {
        double x1, y1, x2, y2;
    };

    void addRectangle(std::vector<Segment> &segments, double cx, double cy, double w, double h)
    {
        const double x0 = cx - w / 2, x1 = cx + w / 2, y0 = cy - h / 2, y1 = cy + h / 2;
        segments.push_back({x0, y0, x1, y0});
        segments.push_back({x1, y0, x1, y1});
        segments.push_back({x1, y1, x0, y1});
        segments.push_back({x0, y1, x0, y0});
    }

    std::vector<Segment> hallWorld()
    {
        std::vector<Segment> segments;
        addRectangle(segments, 1.75, -4.5, 15.5, 21.0);
        for (const auto &b : std::vector<std::array<double, 4>>{{-4.5, -3.0, 1.0, 1.0}, {8.0, -8.0, 1.2, 1.2}, {1.0, -13.5, 1.5, 1.0}, {7.0, 3.5, 1.0, 1.0}, {-4.0, -10.0, 1.0, 1.6}})
        {
            addRectangle(segments, b[0], b[1], b[2], b[3]);
        }
        return segments;
    }

    double raycast(const std::vector<Segment> &segments, double ox, double oy, double angle)
    {
        const double dx = std::cos(angle), dy = std::sin(angle);
        double best = std::numeric_limits<double>::infinity();
        for (const auto &s : segments)
        {
            const double ex = s.x2 - s.x1, ey = s.y2 - s.y1;
            const double denominator = dx * ey - dy * ex;
            if (std::abs(denominator) < 1e-12)
            {
                continue;
            }
            const double t = ((s.x1 - ox) * ey - (s.y1 - oy) * ex) / denominator;
            const double u = ((s.x1 - ox) * dy - (s.y1 - oy) * dx) / denominator;
            if (t > 0 && u >= 0 && u <= 1 && t < best)
            {
                best = t;
            }
        }
        return best;
    }

    const Eigen::Vector2d kLidarInBase(0.11, 0.0);

    std::vector<Eigen::Vector2d> simulateScan(const std::vector<Segment> &world, const Pose2D &base_pose, std::mt19937 &rng, double noise_std = 0.01, double max_range = 12.0)
    {
        std::normal_distribution<double> noise(0.0, 1.0);
        const double c = std::cos(base_pose.yaw), s = std::sin(base_pose.yaw);
        const double ox = base_pose.x + c * kLidarInBase.x(), oy = base_pose.y + s * kLidarInBase.x();

        std::vector<Eigen::Vector2d> points;
        const int bins = 450;
        for (int i = 0; i < bins; ++i)
        {
            const double beam = -M_PI + (i + 0.5) * 2.0 * M_PI / bins;
            double range = raycast(world, ox, oy, base_pose.yaw + beam);
            if (!std::isfinite(range) || range > max_range || range < 0.02)
            {
                continue;
            }
            range += noise_std * noise(rng);
            points.emplace_back(kLidarInBase.x() + range * std::cos(beam), kLidarInBase.y() + range * std::sin(beam));
        }
        return points;
    }
}

TEST(OccupancyGrid, RaycastMarksFreeAndOccupiedCells)
{
    OccupancyGrid grid;
    grid.integrate(Eigen::Vector2d(0.0, 0.0), {Eigen::Vector2d(2.0, 0.0)});

    int ix, iy;
    grid.worldToCell(1.0, 0.0, ix, iy);
    EXPECT_LT(grid.logOdds().at<float>(iy, ix), 0.0f);
    grid.worldToCell(2.0, 0.0, ix, iy);
    EXPECT_GT(grid.logOdds().at<float>(iy, ix), 0.0f);
    EXPECT_TRUE(grid.isOccupied(ix, iy));
    grid.worldToCell(0.0, 1.0, ix, iy);
    EXPECT_EQ(grid.logOdds().at<float>(iy, ix), 0.0f);
}

TEST(OccupancyGrid, IgnoresHitsOutsideTheMap)
{
    OccupancyGrid grid;
    grid.integrate(Eigen::Vector2d(0.0, 0.0), {Eigen::Vector2d(100.0, 0.0)});
    EXPECT_EQ(cv::countNonZero(grid.logOdds()), 0);
}

TEST(ScanMatcher, RecoversASmallKnownDisplacement)
{
    const auto world = hallWorld();
    std::mt19937 rng(3);
    const Pose2D reference{1.0, -4.0, 0.4};

    std::vector<Eigen::Vector2d> hits;
    for (const auto &p : simulateScan(world, reference, rng))
    {
        const Pose2D w = compose(reference, Pose2D{p.x(), p.y(), 0.0});
        hits.emplace_back(w.x, w.y);
    }
    OccupancyGrid grid;
    grid.integrate(Eigen::Vector2d(reference.x + 0.11 * std::cos(reference.yaw), reference.y + 0.11 * std::sin(reference.yaw)), hits);
    LikelihoodField field;
    field.update(grid, reference.x, reference.y, 14.0, 0.10);

    const Pose2D truth{reference.x + 0.06, reference.y - 0.04, reference.yaw + 0.03};
    const auto scan = simulateScan(world, truth, rng);

    ScanMatcher matcher;
    const MatchResult result = matcher.match(field, scan, reference);

    EXPECT_TRUE(result.ok);
    EXPECT_NEAR(result.pose.x, truth.x, 0.015);
    EXPECT_NEAR(result.pose.y, truth.y, 0.015);
    EXPECT_NEAR(result.pose.yaw, truth.yaw, 0.007);
}

namespace
{
    struct LoopResult
    {
        double max_error = 0.0;
        double final_error = 0.0;
        double odom_final_error = 0.0;
        size_t scans = 0;
        size_t matched = 0;
        size_t relocalizations = 0;
        double process_ms = 0.0;
    };

    LoopResult driveLoop(double speed_scale_error, double yaw_rate_bias)
    {
        const auto world = hallWorld();
        std::mt19937 rng(11);
        std::normal_distribution<double> normal(0.0, 1.0);

        const double cx = 1.8, cy = -4.5, ax = 4.0, ay = 5.5;
        const double speed = 0.8, dt = 0.1;
        const double theta_rate = speed / std::sqrt((ax * ax + ay * ay) / 2.0);

        auto truthAt = [&](double theta)
        {
            const double x = cx + ax * std::cos(theta), y = cy + ay * std::sin(theta);
            const double dx = -ax * std::sin(theta), dy = ay * std::cos(theta);
            return Pose2D{x, y, std::atan2(dy, dx)};
        };

        SlamParams params;
        SlamCore slam(params);

        const Pose2D start = truthAt(0.0);
        slam.setMapToOdom(start);

        Pose2D odom;
        Pose2D previous = start;
        LoopResult result;
        const int steps = static_cast<int>((2.0 * M_PI / theta_rate) / dt);
        for (int k = 0; k <= steps; ++k)
        {
            const Pose2D truth = truthAt(k * dt * theta_rate);
            if (k > 0)
            {
                const double distance = std::hypot(truth.x - previous.x, truth.y - previous.y);
                const double dyaw = normalizeAngle(truth.yaw - previous.yaw);
                const double measured_distance = distance * (1.0 + speed_scale_error) + 0.002 * normal(rng);
                const double measured_dyaw = dyaw + yaw_rate_bias * dt + 0.002 * normal(rng);
                const double mid = odom.yaw + 0.5 * measured_dyaw;
                odom.x += measured_distance * std::cos(mid);
                odom.y += measured_distance * std::sin(mid);
                odom.yaw = normalizeAngle(odom.yaw + measured_dyaw);
            }
            previous = truth;

            const auto scan = simulateScan(world, truth, rng);
            const auto t0 = std::chrono::steady_clock::now();
            const SlamResult step = slam.process(scan, kLidarInBase, odom);
            result.process_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

            const double error = std::hypot(step.pose_map.x - truth.x, step.pose_map.y - truth.y);
            result.max_error = std::max(result.max_error, error);
            result.final_error = error;
            const Pose2D odom_only = compose(start, odom);
            result.odom_final_error = std::hypot(odom_only.x - truth.x, odom_only.y - truth.y);
            ++result.scans;
            result.matched += step.matched ? 1 : 0;
        }
        result.relocalizations = slam.relocalizationCount();
        return result;
    }
}

TEST(SlamCore, StaysLockedToTheWorldWhileOdometryDrifts)
{
    const LoopResult result = driveLoop(0.03, 0.03);

    EXPECT_GT(result.odom_final_error, 1.5);
    EXPECT_LT(result.max_error, 0.10);
    EXPECT_LT(result.final_error, 0.06);
    EXPECT_GT(static_cast<double>(result.matched) / result.scans, 0.95);
    EXPECT_EQ(result.relocalizations, 0u);
    std::cout << "mean process time ms: " << result.process_ms / result.scans << " scans " << result.scans << " max err " << result.max_error << " final err " << result.final_error << " odom err " << result.odom_final_error << std::endl;
}

TEST(SlamCore, ExactOdometryDoesNotDegradeTheTrajectory)
{
    const LoopResult result = driveLoop(0.0, 0.0);
    EXPECT_LT(result.max_error, 0.05);
}

TEST(SlamCore, MapRoundTripsThroughFiles)
{
    OccupancyGrid grid;
    grid.integrate(Eigen::Vector2d(0.0, 0.0), {Eigen::Vector2d(2.0, 0.5), Eigen::Vector2d(-1.0, 1.5)});

    const std::string prefix = "/tmp/ferrari_map_roundtrip_test";
    ASSERT_TRUE(saveMap(grid, prefix));

    OccupancyGrid loaded;
    ASSERT_TRUE(loadMap(prefix + ".yaml", loaded));

    int ix, iy;
    ASSERT_TRUE(loaded.worldToCell(2.0, 0.5, ix, iy));
    EXPECT_TRUE(loaded.isOccupied(ix, iy));
    ASSERT_TRUE(loaded.worldToCell(1.0, 0.25, ix, iy));
    EXPECT_LT(loaded.logOdds().at<float>(iy, ix), 0.0f);
    EXPECT_EQ(loaded.width(), grid.width());
}

namespace
{
    Pose2D ellipse(double theta)
    {
        const double ax = 4.0, ay = 5.5;
        return Pose2D{1.8 + ax * std::cos(theta), -4.5 + ay * std::sin(theta), std::atan2(ay * std::cos(theta), -ax * std::sin(theta))};
    }

    struct Recovery
    {
        int scans = -1;
        double error = 0.0;
        double yaw_error = 0.0;
        double slowest_ms = 0.0;
    };

    Recovery recover(SlamCore &slam, const std::vector<Segment> &world, const Pose2D &error_in_pose, double theta, int limit = 40)
    {
        std::mt19937 rng(23);
        const Pose2D start = ellipse(0.0);
        const auto odomAt = [&](const Pose2D &truth)
        { return compose(inverse(start), truth); };

        const Pose2D first = ellipse(theta);
        const Pose2D wrong{first.x + error_in_pose.x, first.y + error_in_pose.y, first.yaw + error_in_pose.yaw};
        slam.setMapToOdom(compose(wrong, inverse(odomAt(first))));

        Recovery recovery;
        for (int k = 0; k < limit; ++k)
        {
            const Pose2D truth = ellipse(theta + 0.01 * k);
            const auto scan = simulateScan(world, truth, rng);
            const auto t0 = std::chrono::steady_clock::now();
            const SlamResult step = slam.process(scan, kLidarInBase, odomAt(truth));
            recovery.slowest_ms = std::max(recovery.slowest_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
            recovery.error = std::hypot(step.pose_map.x - truth.x, step.pose_map.y - truth.y);
            recovery.yaw_error = std::abs(normalizeAngle(step.pose_map.yaw - truth.yaw));
            if (step.relocalized)
            {
                recovery.scans = k + 1;
                break;
            }
        }
        return recovery;
    }

    void buildMap(SlamCore &slam, const std::vector<Segment> &world)
    {
        std::mt19937 rng(11);
        const Pose2D start = ellipse(0.0);
        slam.setMapToOdom(start);
        for (double theta = 0.0; theta <= 2.0 * M_PI; theta += 0.016)
        {
            const Pose2D truth = ellipse(theta);
            slam.process(simulateScan(world, truth, rng), kLidarInBase, compose(inverse(start), truth));
        }
    }
}

TEST(SlamCore, RecoversAfterTheEstimateJumpsAway)
{
    const auto world = hallWorld();
    for (const Pose2D &jump : {Pose2D{0.8, -0.6, 0.4}, Pose2D{-1.0, 1.0, -0.6}, Pose2D{2.5, 2.0, 2.0}, Pose2D{-3.0, -1.5, M_PI}})
    {
        SlamCore slam{SlamParams()};
        buildMap(slam, world);
        const Recovery recovery = recover(slam, world, jump, 1.3);
        std::cout << "jump " << jump.x << " " << jump.y << " " << jump.yaw << ": relocalized after " << recovery.scans << " scans, error " << recovery.error << " m, " << recovery.yaw_error << " rad, slowest scan " << recovery.slowest_ms << " ms" << std::endl;
        EXPECT_GT(recovery.scans, 0);
        EXPECT_LT(recovery.error, 0.10);
        EXPECT_LT(recovery.yaw_error, 0.05);
    }
}

TEST(SlamCore, FindsItsPoseInALoadedMapFromAWrongInitialPose)
{
    const auto world = hallWorld();
    SlamCore builder{SlamParams()};
    buildMap(builder, world);

    SlamParams params;
    params.mapping = false;
    SlamCore slam(params);
    slam.setGrid(builder.grid());
    slam.setMapToOdom(ellipse(2.5));
    std::mt19937 rng(2);
    slam.process(simulateScan(world, ellipse(2.5), rng), kLidarInBase, Pose2D{});

    const Recovery recovery = recover(slam, world, Pose2D{2.0, -1.5, 1.5}, 2.5);
    EXPECT_GT(recovery.scans, 0);
    EXPECT_LT(recovery.error, 0.10);
}

TEST(SlamCore, DoesNotGuessInASymmetricRoom)
{
    std::vector<Segment> world;
    addRectangle(world, 0.0, 0.0, 8.0, 8.0);
    std::mt19937 rng(4);

    SlamCore slam{SlamParams()};
    for (int k = 0; k < 40; ++k)
    {
        const Pose2D truth{-1.0 + 0.05 * k, 0.0, 0.0};
        slam.process(simulateScan(world, truth, rng), kLidarInBase, truth);
    }

    slam.setMapToOdom(Pose2D{0.9, 1.1, 0.7});
    int relocalized = 0;
    for (int k = 0; k < 40; ++k)
    {
        const Pose2D truth{1.0, 0.0, 0.0};
        relocalized += slam.process(simulateScan(world, truth, rng), kLidarInBase, truth).relocalized ? 1 : 0;
    }
    EXPECT_EQ(relocalized, 0);
}

TEST(SlamCore, DoesNotIntegrateScansThatDisagreeWithTheMap)
{
    const auto world = hallWorld();
    SlamCore slam{SlamParams()};
    buildMap(slam, world);
    const size_t keyframes = slam.keyframeCount();
    recover(slam, world, Pose2D{1.0, 1.0, 0.8}, 0.7, 4);
    EXPECT_EQ(slam.keyframeCount(), keyframes);
}

TEST(SlamCore, UpdatesTheMapWhileStandingStill)
{
    const auto world = hallWorld();
    auto blocked = world;
    addRectangle(blocked, 5.8, -3.75, 0.6, 0.2);

    SlamCore slam{SlamParams()};
    buildMap(slam, world);

    std::mt19937 rng(31);
    const Pose2D truth = ellipse(0.0);
    const auto stand = [&](const std::vector<Segment> &surroundings)
    {
        for (int k = 0; k < 40; ++k)
        {
            slam.process(simulateScan(surroundings, truth, rng), kLidarInBase, Pose2D{});
        }
    };
    const auto boxInTheMap = [&]()
    {
        for (double y = -3.90; y <= -3.80; y += 0.05)
        {
            int ix, iy;
            slam.grid().worldToCell(5.8, y, ix, iy);
            if (slam.grid().isOccupied(ix, iy))
            {
                return true;
            }
        }
        return false;
    };

    stand(world);
    const size_t keyframes = slam.keyframeCount();
    ASSERT_FALSE(boxInTheMap());

    stand(blocked);
    EXPECT_TRUE(boxInTheMap());

    stand(world);
    EXPECT_FALSE(boxInTheMap());
    EXPECT_EQ(slam.keyframeCount(), keyframes);
}

TEST(SlamCore, ResetStartsANewMapWhereTheCarStands)
{
    const auto world = hallWorld();
    SlamCore slam{SlamParams()};
    buildMap(slam, world);
    const auto occupied = [&]()
    {
        const cv::Mat mask = slam.grid().logOdds() > SlamParams().grid.occupied_threshold;
        return cv::countNonZero(mask);
    };
    const int before = occupied();
    const Pose2D map_to_odom = slam.mapToOdom();
    ASSERT_GT(before, 0);

    slam.reset();

    EXPECT_EQ(occupied(), 0);
    EXPECT_DOUBLE_EQ(slam.mapToOdom().x, map_to_odom.x);
    EXPECT_DOUBLE_EQ(slam.mapToOdom().yaw, map_to_odom.yaw);
    std::mt19937 rng(31);
    const Pose2D here = ellipse(0.0);
    for (int k = 0; k < 5; ++k)
    {
        slam.process(simulateScan(world, here, rng), kLidarInBase, Pose2D{});
    }
    EXPECT_GT(occupied(), 0);
    EXPECT_LT(occupied(), before);
}

TEST(PoseGraph, SpreadsTheDriftOfASquareLoop)
{
    PoseGraph graph;
    Pose2D truth, drifted;
    std::vector<Pose2D> truths{truth};
    graph.addNode(drifted);
    for (int k = 1; k <= 40; ++k)
    {
        const Pose2D step{0.5, 0.0, k % 10 == 0 ? M_PI / 2.0 : 0.0};
        const Pose2D measured{step.x * 1.03, step.y, step.yaw + 0.01};
        truth = compose(truth, step);
        drifted = compose(drifted, measured);
        truths.push_back(truth);
        graph.addNode(drifted);
        graph.addEdge({static_cast<size_t>(k - 1), static_cast<size_t>(k), measured, 0.02, 0.01, false});
    }
    const double before = std::hypot(graph.node(40).x - truth.x, graph.node(40).y - truth.y);
    graph.addEdge({0, 40, compose(inverse(truths.front()), truth), 0.01, 0.005, true});

    ASSERT_TRUE(graph.optimize());
    EXPECT_GT(before, 1.0);
    EXPECT_LT(std::hypot(graph.node(40).x - truth.x, graph.node(40).y - truth.y), 0.05);
    EXPECT_LT(std::hypot(graph.node(20).x - truths[20].x, graph.node(20).y - truths[20].y), 0.4);
}

namespace
{
    std::vector<Segment> ringWorld()
    {
        std::vector<Segment> segments;
        addRectangle(segments, 0.0, 0.0, 14.0, 10.0);
        addRectangle(segments, 0.0, 0.0, 11.0, 7.0);
        addRectangle(segments, -5.0, -4.85, 0.5, 0.3);
        addRectangle(segments, -3.9, -3.65, 0.3, 0.3);
        addRectangle(segments, -6.85, -2.9, 0.3, 0.6);
        return segments;
    }

    struct RingResult
    {
        double error_before_return = 0.0;
        double final_error = 0.0;
        double start_wall_offset = 0.0;
        size_t loops = 0;
        double slowest_ms = 0.0;
    };

    RingResult driveRing(bool loop_closure)
    {
        const auto world = ringWorld();
        std::mt19937 rng(17);
        SlamParams params;
        params.loop.enabled = loop_closure;
        params.relocalization = false;
        params.map_inlier_ratio = 0.0;
        SlamCore slam(params);

        Pose2D truth{-4.0, -4.25, 0.0}, odom;
        slam.setMapToOdom(truth);

        RingResult result;
        const auto advance = [&](double distance, double turn, double slip)
        {
            truth = compose(truth, Pose2D{distance, 0.0, turn});
            odom = compose(odom, Pose2D{distance * slip, 0.0, turn});
            const auto scan = simulateScan(world, truth, rng, 0.01, 4.0);
            const auto t0 = std::chrono::steady_clock::now();
            const SlamResult step = slam.process(scan, kLidarInBase, odom);
            result.slowest_ms = std::max(result.slowest_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
            result.final_error = std::hypot(step.pose_map.x - truth.x, step.pose_map.y - truth.y);
        };
        const auto straight = [&](double length, double slip)
        {
            for (int k = 0; k < static_cast<int>(std::round(length / 0.08)); ++k)
            {
                advance(0.08, 0.0, slip);
            }
        };
        const auto corner = [&]()
        {
            for (int k = 0; k < 30; ++k)
            {
                advance(0.0, M_PI / 60.0, 1.0);
            }
        };

        straight(10.24, 1.0);
        corner();
        straight(8.48, 1.25);
        corner();
        straight(12.48, 1.0);
        corner();
        straight(8.48, 1.0);
        result.error_before_return = result.final_error;
        corner();
        straight(6.0, 1.0);
        result.loops = slam.loopCount();

        int ix, iy;
        for (double y = -5.6; y <= -4.4; y += params.grid.resolution)
        {
            if (slam.grid().worldToCell(-3.0, y, ix, iy) && slam.grid().isOccupied(ix, iy))
            {
                result.start_wall_offset = std::max(result.start_wall_offset, std::abs(y + 5.0));
            }
        }
        std::cout << "loop closure " << loop_closure << ": error before return " << result.error_before_return << " m, final " << result.final_error
                  << " m, wall offset " << result.start_wall_offset << " m, loops " << result.loops << ", keyframes " << slam.keyframeCount() << ", slowest scan " << result.slowest_ms << " ms" << std::endl;
        return result;
    }
}

TEST(SlamCore, ClosesALoopAndRemovesTheAccumulatedDrift)
{
    const RingResult open = driveRing(false);
    const RingResult closed = driveRing(true);

    EXPECT_EQ(open.loops, 0u);
    EXPECT_GT(closed.loops, 0u);
    EXPECT_LT(closed.final_error, 0.15);
    EXPECT_LT(closed.final_error, 0.5 * open.final_error);
}

TEST(Deskew, TimesEachBeamByTheClockwiseSweepOfTheSensor)
{
    EXPECT_NEAR(sweepFraction(0.0), 0.0, 1e-12);
    EXPECT_NEAR(sweepFraction(-M_PI / 2.0), 0.25, 1e-12);
    EXPECT_NEAR(sweepFraction(-M_PI), 0.5, 1e-12);
    EXPECT_NEAR(sweepFraction(M_PI / 2.0), 0.75, 1e-12);
}

TEST(SlamCore, DoesNotDrawAScanThatOnlyPartlyAgreesWithTheMap)
{
    auto world = hallWorld();
    SlamCore slam{SlamParams()};
    buildMap(slam, world);
    const size_t keyframes = slam.keyframeCount();

    addRectangle(world, ellipse(0.3).x - 1.0, ellipse(0.3).y, 0.6, 0.6);
    std::mt19937 rng(5);
    const Pose2D start = ellipse(0.0);
    size_t partial = 0;
    for (int k = 0; k < 10; ++k)
    {
        const Pose2D truth = ellipse(0.3 + 0.02 * k);
        const SlamResult step = slam.process(simulateScan(world, truth, rng), kLidarInBase, compose(inverse(start), truth));
        partial += step.inlier_ratio < 0.9 && !step.suspect ? 1 : 0;
    }
    EXPECT_GT(partial, 0u);
    EXPECT_LE(slam.keyframeCount() - keyframes, 10 - partial);
}
