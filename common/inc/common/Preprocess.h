#pragma once

#include "common/EventGraph.h"
#include "common/ExactDistanceTable.h"

#include <climits>
#include <memory>
#include <string>
#include <vector>

namespace common
{

const int UNREACHABLE = INT_MAX / 2;

struct PreprocessResult
{
    bool ok = false;
    std::string error;
    EventGraph event_graph;
    std::shared_ptr<ExactDistanceTable> exact_distance_table;
    int makespan_lower_bound = 0;
};

int distance_to_goal_vertex(const PreprocessResult& preprocess, int vertex, int goal_vertex);
PreprocessResult preprocess_instance(const Instance& instance);

} // namespace common
