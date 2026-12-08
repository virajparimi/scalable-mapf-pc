#pragma once

#include "common/EventGraph.h"

#include <cstdint>
#include <string>
#include <vector>

namespace common
{

struct CheckResult
{
    bool ok = false;
    std::string message;
};

int64_t compute_sum_of_costs(
    const std::vector<std::vector<int>>& paths,
    const EventGraph& graph);

int64_t compute_sum_of_loss(
    const std::vector<std::vector<int>>& paths,
    const std::vector<int>& completion_time,
    const EventGraph& graph);

CheckResult check_solution(
    const Instance& instance,
    const std::vector<std::vector<int>>& paths,
    const std::vector<int>& completion_time);

} // namespace common
