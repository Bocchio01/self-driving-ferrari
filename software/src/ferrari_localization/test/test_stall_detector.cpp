#include <cmath>
#include <limits>
#include <random>
#include <vector>

#include <gtest/gtest.h>

#include "ferrari_localization/stall_detector.hpp"

using namespace ferrari_localization;

namespace
{
    struct Segment
    {
        double x1, y1, x2, y2;
    };

    struct Pose
    {
        double x = 0.0, y = 0.0, yaw = 0.0;
    };

    std::vector<Segment> box(double cx, double cy, double w, double h)
    {
        const double x0 = cx - w / 2, x1 = cx + w / 2, y0 = cy - h / 2, y1 = cy + h / 2;
        return {{x0, y0, x1, y0}, {x1, y0, x1, y1}, {x1, y1, x0, y1}, {x0, y1, x0, y0}};
    }

    std::vector<Segment> room()
    {
        auto world = box(0.0, 0.0, 6.0, 4.0);
        for (const auto &s : box(1.5, 1.0, 0.5, 0.5))
        {
            world.push_back(s);
        }
        return world;
    }

    std::vector<Segment> corridor()
    {
        return {{-60.0, 0.8, 60.0, 0.8}, {-60.0, -0.8, 60.0, -0.8}};
    }

    const Eigen::Vector2d kSensor(0.11, 0.0);
    const double kSensorYaw = M_PI / 2.0;

    RangeScan simulate(const std::vector<Segment> &world, const Pose &base, std::mt19937 &rng)
    {
        std::normal_distribution<double> noise(0.0, 0.01);
        RangeScan scan;
        scan.angle_min = -M_PI;
        scan.angle_increment = 2.0 * M_PI / 450.0;
        scan.ranges.assign(450, std::numeric_limits<float>::infinity());
        const double ox = base.x + std::cos(base.yaw) * kSensor.x(), oy = base.y + std::sin(base.yaw) * kSensor.x();
        for (int i = 0; i < 450; ++i)
        {
            const double heading = base.yaw + kSensorYaw + scan.angle_min + i * scan.angle_increment;
            const double dx = std::cos(heading), dy = std::sin(heading);
            double best = std::numeric_limits<double>::infinity();
            for (const auto &s : world)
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
            if (best < 12.0)
            {
                scan.ranges[i] = static_cast<float>(best + noise(rng));
            }
        }
        return scan;
    }

    class Drive
    {
    public:
        explicit Drive(const std::vector<Segment> &world) : world_(world), rng_(5)
        {
            detector.setSensorPose(kSensor, Eigen::Rotation2Dd(kSensorYaw).toRotationMatrix());
        }

        int run(int scans, double true_speed, double wheel_speed, double yaw_rate = 0.0)
        {
            int stalled = 0;
            for (int k = 0; k < scans; ++k)
            {
                for (int step = 0; step < 5; ++step)
                {
                    pose_.yaw += yaw_rate * 0.02;
                    pose_.x += true_speed * std::cos(pose_.yaw) * 0.02;
                    pose_.y += true_speed * std::sin(pose_.yaw) * 0.02;
                    detector.addMotion(0.02, wheel_speed, yaw_rate);
                }
                stamp_ += 0.1;
                stalled += detector.addScan(stamp_, simulate(world_, pose_, rng_)) ? 1 : 0;
            }
            return stalled;
        }

        StallDetector detector;

    private:
        std::vector<Segment> world_;
        std::mt19937 rng_;
        Pose pose_{-2.5, -0.2, 0.0};
        double stamp_ = 100.0;
    };
}

TEST(StallDetector, StaysQuietWhileTheCarReallyMoves)
{
    Drive drive(room());
    EXPECT_EQ(drive.run(40, 0.8, 0.8), 0);
}

TEST(StallDetector, FlagsSpinningWheelsAndReleasesWhenTheCarMovesAgain)
{
    Drive drive(room());
    drive.run(20, 0.5, 0.5);
    drive.run(20, 0.0, 1.5);
    EXPECT_TRUE(drive.detector.stalled());
    drive.run(10, 0.6, 0.6);
    EXPECT_FALSE(drive.detector.stalled());
}

TEST(StallDetector, DetectsASlowWheelSpin)
{
    Drive drive(room());
    drive.run(5, 0.0, 0.0);
    drive.run(20, 0.0, 0.3);
    EXPECT_TRUE(drive.detector.stalled());
}

TEST(StallDetector, ReleasesWhenTheWheelsStop)
{
    Drive drive(room());
    drive.run(20, 0.0, 1.0);
    ASSERT_TRUE(drive.detector.stalled());
    drive.run(10, 0.0, 0.0);
    EXPECT_FALSE(drive.detector.stalled());
}

TEST(StallDetector, DoesNotFlagAFeaturelessCorridor)
{
    Drive drive(corridor());
    EXPECT_EQ(drive.run(40, 0.8, 0.8), 0);
}

TEST(StallDetector, StaysQuietWhileTurning)
{
    Drive drive(room());
    EXPECT_EQ(drive.run(40, 0.5, 0.5, 0.6), 0);
}

TEST(StallDetector, FlagsAStallWhileTheCarIsSwungOnTheSpot)
{
    Drive drive(room());
    drive.run(5, 0.0, 0.0);
    drive.run(20, 0.0, 0.8, 0.4);
    EXPECT_TRUE(drive.detector.stalled());
}
