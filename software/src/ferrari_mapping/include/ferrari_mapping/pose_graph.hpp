#pragma once

#include <cstddef>
#include <vector>

#include "ferrari_mapping/pose2d.hpp"

namespace ferrari_mapping
{
    struct GraphEdge
    {
        size_t from = 0;
        size_t to = 0;
        Pose2D measurement;
        double translation_sigma = 0.02;
        double rotation_sigma = 0.01;
        bool robust = false;
    };

    class PoseGraph
    {
    public:
        size_t addNode(const Pose2D &pose);
        void addEdge(const GraphEdge &edge) { edges_.push_back(edge); }
        bool optimize(int max_iterations = 20, double robust_threshold = 5.0);
        void clear();

        const Pose2D &node(size_t index) const { return nodes_[index]; }
        size_t size() const { return nodes_.size(); }

    private:
        std::vector<Pose2D> nodes_;
        std::vector<GraphEdge> edges_;
    };
}
