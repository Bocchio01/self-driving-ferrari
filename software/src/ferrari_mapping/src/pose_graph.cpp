#include "ferrari_mapping/pose_graph.hpp"

#include <algorithm>
#include <cmath>

#include <Eigen/Dense>
#include <Eigen/Sparse>

namespace ferrari_mapping
{
    size_t PoseGraph::addNode(const Pose2D &pose)
    {
        nodes_.push_back(pose);
        return nodes_.size() - 1;
    }

    void PoseGraph::clear()
    {
        nodes_.clear();
        edges_.clear();
    }

    bool PoseGraph::optimize(int max_iterations, double robust_threshold)
    {
        if (nodes_.size() < 2 || edges_.empty())
        {
            return false;
        }
        const int size = static_cast<int>(3 * nodes_.size());

        for (int iteration = 0; iteration < max_iterations; ++iteration)
        {
            std::vector<Eigen::Triplet<double>> triplets;
            triplets.reserve(36 * edges_.size() + size);
            Eigen::VectorXd gradient = Eigen::VectorXd::Zero(size);

            for (const auto &edge : edges_)
            {
                const Pose2D &from = nodes_[edge.from], &to = nodes_[edge.to];
                const double c = std::cos(from.yaw), s = std::sin(from.yaw);
                const Eigen::Vector2d delta(to.x - from.x, to.y - from.y);
                Eigen::Matrix2d to_local, to_local_derivative;
                to_local << c, s, -s, c;
                to_local_derivative << -s, c, -c, -s;
                const Eigen::Matrix2d to_measurement = Eigen::Rotation2Dd(edge.measurement.yaw).toRotationMatrix().transpose();

                Eigen::Vector3d error;
                error.head<2>() = to_measurement * (to_local * delta - Eigen::Vector2d(edge.measurement.x, edge.measurement.y));
                error(2) = normalizeAngle(to.yaw - from.yaw - edge.measurement.yaw);

                Eigen::Matrix3d a = Eigen::Matrix3d::Zero(), b = Eigen::Matrix3d::Zero();
                a.block<2, 2>(0, 0) = -to_measurement * to_local;
                a.block<2, 1>(0, 2) = to_measurement * (to_local_derivative * delta);
                a(2, 2) = -1.0;
                b.block<2, 2>(0, 0) = to_measurement * to_local;
                b(2, 2) = 1.0;

                const double translation = 1.0 / (edge.translation_sigma * edge.translation_sigma);
                Eigen::Matrix3d information = Eigen::Vector3d(translation, translation, 1.0 / (edge.rotation_sigma * edge.rotation_sigma)).asDiagonal();
                const double chi = std::sqrt(error.dot(information * error));
                if (edge.robust && chi > robust_threshold)
                {
                    information *= robust_threshold / chi;
                }

                const int i = static_cast<int>(3 * edge.from), j = static_cast<int>(3 * edge.to);
                const auto add = [&triplets](int row, int column, const Eigen::Matrix3d &block)
                {
                    for (int r = 0; r < 3; ++r)
                    {
                        for (int k = 0; k < 3; ++k)
                        {
                            triplets.emplace_back(row + r, column + k, block(r, k));
                        }
                    }
                };
                add(i, i, a.transpose() * information * a);
                add(i, j, a.transpose() * information * b);
                add(j, i, b.transpose() * information * a);
                add(j, j, b.transpose() * information * b);
                gradient.segment<3>(i) += a.transpose() * information * error;
                gradient.segment<3>(j) += b.transpose() * information * error;
            }

            for (int k = 0; k < size; ++k)
            {
                triplets.emplace_back(k, k, k < 3 ? 1e9 : 1e-6);
            }

            Eigen::SparseMatrix<double> hessian(size, size);
            hessian.setFromTriplets(triplets.begin(), triplets.end());
            const Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(hessian);
            if (solver.info() != Eigen::Success)
            {
                return false;
            }
            const Eigen::VectorXd step = solver.solve(-gradient);

            for (size_t n = 0; n < nodes_.size(); ++n)
            {
                nodes_[n].x += step(3 * n);
                nodes_[n].y += step(3 * n + 1);
                nodes_[n].yaw = normalizeAngle(nodes_[n].yaw + step(3 * n + 2));
            }
            if (step.cwiseAbs().maxCoeff() < 1e-4)
            {
                break;
            }
        }
        return true;
    }
}
