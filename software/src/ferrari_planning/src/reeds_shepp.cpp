#include "ferrari_planning/reeds_shepp.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace ferrari_planning
{
    namespace
    {
        constexpr int kLeft = 1;
        constexpr int kStraight = 0;
        constexpr int kRight = -1;
        constexpr double kEps = 1.0e-9;

        struct Solution
        {
            double t = 0.0;
            double u = 0.0;
            double v = 0.0;
        };

        double wrap(double angle)
        {
            return std::remainder(angle, 2.0 * M_PI);
        }

        void polar(double x, double y, double &r, double &theta)
        {
            r = std::hypot(x, y);
            theta = std::atan2(y, x);
        }

        void tauOmega(double u, double v, double xi, double eta, double phi, double &tau, double &omega)
        {
            const double delta = wrap(u - v);
            const double a = std::sin(u) - std::sin(delta);
            const double b = std::cos(u) - std::cos(delta) - 1.0;
            const double t1 = std::atan2(eta * a - xi * b, xi * a + eta * b);
            const double t2 = 2.0 * (std::cos(delta) - std::cos(v) - std::cos(u)) + 3.0;
            tau = t2 < 0.0 ? wrap(t1 + M_PI) : wrap(t1);
            omega = wrap(tau - u + v - phi);
        }

        bool lpSpLp(double x, double y, double phi, Solution &s)
        {
            polar(x - std::sin(phi), y - 1.0 + std::cos(phi), s.u, s.t);
            s.v = wrap(phi - s.t);
            return s.t >= -kEps && s.v >= -kEps;
        }

        bool lpSpRp(double x, double y, double phi, Solution &s)
        {
            double u1, t1;
            polar(x + std::sin(phi), y - 1.0 - std::cos(phi), u1, t1);
            if (u1 * u1 < 4.0)
            {
                return false;
            }
            s.u = std::sqrt(u1 * u1 - 4.0);
            s.t = wrap(t1 + std::atan2(2.0, s.u));
            s.v = wrap(s.t - phi);
            return s.t >= -kEps && s.v >= -kEps;
        }

        bool lpRmL(double x, double y, double phi, Solution &s)
        {
            double u1, theta;
            polar(x - std::sin(phi), y - 1.0 + std::cos(phi), u1, theta);
            if (u1 > 4.0)
            {
                return false;
            }
            s.u = -2.0 * std::asin(0.25 * u1);
            s.t = wrap(theta + 0.5 * s.u + M_PI);
            s.v = wrap(phi - s.t + s.u);
            return s.t >= -kEps && s.u <= kEps;
        }

        bool lpRupLumRm(double x, double y, double phi, Solution &s)
        {
            const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
            const double rho = 0.25 * (2.0 + std::hypot(xi, eta));
            if (rho > 1.0)
            {
                return false;
            }
            s.u = std::acos(rho);
            tauOmega(s.u, -s.u, xi, eta, phi, s.t, s.v);
            return s.t >= -kEps && s.v <= kEps;
        }

        bool lpRumLumRp(double x, double y, double phi, Solution &s)
        {
            const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
            const double rho = (20.0 - xi * xi - eta * eta) / 16.0;
            if (rho < 0.0 || rho > 1.0)
            {
                return false;
            }
            s.u = -std::acos(rho);
            if (s.u < -M_PI_2)
            {
                return false;
            }
            tauOmega(s.u, s.u, xi, eta, phi, s.t, s.v);
            return s.t >= -kEps && s.v >= -kEps;
        }

        bool lpRmSmLm(double x, double y, double phi, Solution &s)
        {
            double rho, theta;
            polar(x - std::sin(phi), y - 1.0 + std::cos(phi), rho, theta);
            if (rho < 2.0)
            {
                return false;
            }
            const double r = std::sqrt(rho * rho - 4.0);
            s.u = 2.0 - r;
            s.t = wrap(theta + std::atan2(r, -2.0));
            s.v = wrap(phi - M_PI_2 - s.t);
            return s.t >= -kEps && s.u <= kEps && s.v <= kEps;
        }

        bool lpRmSmRm(double x, double y, double phi, Solution &s)
        {
            const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
            double rho, theta;
            polar(-eta, xi, rho, theta);
            if (rho < 2.0)
            {
                return false;
            }
            s.t = theta;
            s.u = 2.0 - rho;
            s.v = wrap(s.t + M_PI_2 - phi);
            return s.t >= -kEps && s.u <= kEps && s.v <= kEps;
        }

        bool lpRmSLmRp(double x, double y, double phi, Solution &s)
        {
            const double xi = x + std::sin(phi), eta = y - 1.0 - std::cos(phi);
            const double rho = std::hypot(xi, eta);
            if (rho < 2.0)
            {
                return false;
            }
            s.u = 4.0 - std::sqrt(rho * rho - 4.0);
            if (s.u > kEps)
            {
                return false;
            }
            s.t = wrap(std::atan2((4.0 - s.u) * xi - 2.0 * eta, -2.0 * xi + (s.u - 4.0) * eta));
            s.v = wrap(s.t - phi);
            return s.t >= -kEps && s.v >= -kEps;
        }

        void add(std::vector<ReedsSheppPath> &paths, double radius, std::initializer_list<int> steer, std::initializer_list<double> segments, bool timeflip, bool reflect)
        {
            ReedsSheppPath path;
            path.radius = radius;
            path.count = static_cast<int>(steer.size());
            std::transform(steer.begin(), steer.end(), path.steer.begin(), [reflect](int s)
                           { return reflect ? -s : s; });
            std::transform(segments.begin(), segments.end(), path.segments.begin(), [timeflip](double l)
                           { return timeflip ? -l : l; });
            paths.push_back(path);
        }
    }

    double ReedsSheppPath::length() const
    {
        double total = 0.0;
        for (int i = 0; i < count; ++i)
        {
            total += std::abs(segments[i]);
        }
        return total * radius;
    }

    std::vector<ReedsSheppPath> reedsSheppPaths(const PlannerPose &start, const PlannerPose &goal, double radius)
    {
        const double dx = goal.x - start.x, dy = goal.y - start.y;
        const double c = std::cos(start.yaw), s = std::sin(start.yaw);
        const double x = (c * dx + s * dy) / radius;
        const double y = (-s * dx + c * dy) / radius;
        const double phi = wrap(goal.yaw - start.yaw);
        const double xb = x * std::cos(phi) + y * std::sin(phi);
        const double yb = x * std::sin(phi) - y * std::cos(phi);
        const double q = M_PI_2;

        std::vector<ReedsSheppPath> paths;
        paths.reserve(48);
        for (const bool timeflip : {false, true})
        {
            for (const bool reflect : {false, true})
            {
                const double sx = timeflip ? -1.0 : 1.0, sy = reflect ? -1.0 : 1.0;
                const double px = sx * x, py = sy * y, bx = sx * xb, by = sy * yb, p = sx * sy * phi;
                Solution a;
                if (lpSpLp(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kStraight, kLeft}, {a.t, a.u, a.v}, timeflip, reflect);
                }
                if (lpSpRp(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kStraight, kRight}, {a.t, a.u, a.v}, timeflip, reflect);
                }
                if (lpRmL(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kRight, kLeft}, {a.t, a.u, a.v}, timeflip, reflect);
                }
                if (lpRmL(bx, by, p, a))
                {
                    add(paths, radius, {kLeft, kRight, kLeft}, {a.v, a.u, a.t}, timeflip, reflect);
                }
                if (lpRupLumRm(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kRight, kLeft, kRight}, {a.t, a.u, -a.u, a.v}, timeflip, reflect);
                }
                if (lpRumLumRp(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kRight, kLeft, kRight}, {a.t, a.u, a.u, a.v}, timeflip, reflect);
                }
                if (lpRmSmLm(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kRight, kStraight, kLeft}, {a.t, -q, a.u, a.v}, timeflip, reflect);
                }
                if (lpRmSmRm(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kRight, kStraight, kRight}, {a.t, -q, a.u, a.v}, timeflip, reflect);
                }
                if (lpRmSmLm(bx, by, p, a))
                {
                    add(paths, radius, {kLeft, kStraight, kRight, kLeft}, {a.v, a.u, -q, a.t}, timeflip, reflect);
                }
                if (lpRmSmRm(bx, by, p, a))
                {
                    add(paths, radius, {kRight, kStraight, kRight, kLeft}, {a.v, a.u, -q, a.t}, timeflip, reflect);
                }
                if (lpRmSLmRp(px, py, p, a))
                {
                    add(paths, radius, {kLeft, kRight, kStraight, kLeft, kRight}, {a.t, -q, a.u, -q, a.v}, timeflip, reflect);
                }
            }
        }
        return paths;
    }

    PlannerPose advanceArc(const PlannerPose &pose, double curvature, double distance)
    {
        PlannerPose next = pose;
        next.yaw = wrap(pose.yaw + curvature * distance);
        if (std::abs(curvature) < kEps)
        {
            next.x += distance * std::cos(pose.yaw);
            next.y += distance * std::sin(pose.yaw);
        }
        else
        {
            next.x += (std::sin(next.yaw) - std::sin(pose.yaw)) / curvature;
            next.y += (std::cos(pose.yaw) - std::cos(next.yaw)) / curvature;
        }
        return next;
    }

    std::vector<PlannerPose> sampleReedsShepp(const ReedsSheppPath &path, const PlannerPose &start, double spacing)
    {
        std::vector<PlannerPose> poses;
        PlannerPose from = start;
        for (int i = 0; i < path.count; ++i)
        {
            const double distance = path.segments[i] * path.radius;
            if (std::abs(distance) < 1.0e-6)
            {
                continue;
            }
            const double curvature = path.steer[i] / path.radius;
            const int pieces = std::max(1, static_cast<int>(std::ceil(std::abs(distance) / spacing)));
            for (int k = 1; k <= pieces; ++k)
            {
                poses.push_back(advanceArc(from, curvature, distance * k / pieces));
            }
            from = poses.back();
        }
        return poses;
    }
}
