#pragma once

#include "common/Instance.h"

#include <array>
#include <cstdint>
#include <memory>
#include <vector>

namespace common
{

class ExactDistanceTable
{
public:
    static std::shared_ptr<ExactDistanceTable> build(
        const Instance& instance,
        const std::vector<int>& goal_vertices);

    int distance(int vertex, int goal_vertex) const;

private:
    int goal_index(int goal_vertex) const;
    template <typename Distance>
    std::vector<Distance> bfs(int source_compact, Distance unreachable) const;

    int map_size_ = 0;
    bool use_16_bit_ = true;
    std::vector<int> goals_;
    std::vector<int> vertex_to_compact_;
    std::vector<int> compact_to_vertex_;
    std::vector<std::array<int, 4>> adjacency_;
    std::vector<unsigned char> degree_;
    std::vector<std::vector<uint16_t>> distances_16_;
    std::vector<std::vector<uint32_t>> distances_32_;
};

} // namespace common
