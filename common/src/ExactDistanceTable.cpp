#include "common/ExactDistanceTable.h"

#include "common/Preprocess.h"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

namespace common
{
namespace
{

constexpr uint16_t U16_UNREACHABLE = std::numeric_limits<uint16_t>::max();
constexpr uint32_t U32_UNREACHABLE = std::numeric_limits<uint32_t>::max();

} // namespace

std::shared_ptr<ExactDistanceTable> ExactDistanceTable::build(
    const Instance& instance,
    const std::vector<int>& goal_vertices)
{
    auto table = std::make_shared<ExactDistanceTable>();
    table->map_size_ = instance.map_size;
    table->goals_ = goal_vertices;
    table->vertex_to_compact_.assign(instance.map_size, -1);
    for (int vertex = 0; vertex < instance.map_size; vertex++)
    {
        if (instance.isObstacle(vertex))
            continue;
        table->vertex_to_compact_[vertex] = static_cast<int>(table->compact_to_vertex_.size());
        table->compact_to_vertex_.push_back(vertex);
    }

    const int num_free = static_cast<int>(table->compact_to_vertex_.size());
    table->adjacency_.resize(num_free);
    table->degree_.assign(num_free, 0);
    for (int compact = 0; compact < num_free; compact++)
    {
        for (int neighbor : instance.getNeighbors(table->compact_to_vertex_[compact]))
            table->adjacency_[compact][table->degree_[compact]++] = table->vertex_to_compact_[neighbor];
    }

    table->use_16_bit_ = num_free <= static_cast<int>(U16_UNREACHABLE);
    for (int goal : goal_vertices)
    {
        const int source = table->vertex_to_compact_[goal];
        if (table->use_16_bit_)
            table->distances_16_.push_back(table->bfs<uint16_t>(source, U16_UNREACHABLE));
        else
            table->distances_32_.push_back(table->bfs<uint32_t>(source, U32_UNREACHABLE));
    }
    return table;
}

int ExactDistanceTable::goal_index(int goal_vertex) const
{
    const auto found = std::lower_bound(goals_.begin(), goals_.end(), goal_vertex);
    if (found == goals_.end() || *found != goal_vertex)
        return -1;
    return static_cast<int>(found - goals_.begin());
}

template <typename Distance>
std::vector<Distance> ExactDistanceTable::bfs(int source_compact, Distance unreachable) const
{
    std::vector<Distance> result(compact_to_vertex_.size(), unreachable);
    std::vector<int> queue;
    queue.reserve(compact_to_vertex_.size());
    result[source_compact] = 0;
    queue.push_back(source_compact);
    for (size_t next = 0; next < queue.size(); next++)
    {
        const int current = queue[next];
        for (int slot = 0; slot < degree_[current]; slot++)
        {
            const int neighbor = adjacency_[current][slot];
            if (result[neighbor] != unreachable)
                continue;
            result[neighbor] = static_cast<Distance>(result[current] + 1);
            queue.push_back(neighbor);
        }
    }
    return result;
}

int ExactDistanceTable::distance(int vertex, int goal_vertex) const
{
    if (vertex < 0 || vertex >= map_size_)
        return UNREACHABLE;
    const int compact = vertex_to_compact_[vertex];
    const int source = goal_index(goal_vertex);
    if (compact < 0 || source < 0)
        return UNREACHABLE;
    if (use_16_bit_)
    {
        const uint16_t value = distances_16_[source][compact];
        return value == U16_UNREACHABLE ? UNREACHABLE : static_cast<int>(value);
    }
    const uint32_t value = distances_32_[source][compact];
    return value == U32_UNREACHABLE ? UNREACHABLE : static_cast<int>(value);
}

} // namespace common
