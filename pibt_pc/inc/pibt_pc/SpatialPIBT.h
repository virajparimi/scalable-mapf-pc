#pragma once

#include "pibt_pc/Priority.h"

#include <random>
#include <vector>

namespace pibt_pc
{

// One PIBT step. Agents choose their next vertex in decreasing motion-key order.
std::vector<int> plan_next_positions(
    const Instance& instance,
    const common::PreprocessResult& preprocess,
    const common::RuntimeState& state,
    const std::vector<MotionKey>& motion_keys,
    std::mt19937& rng);

} // namespace pibt_pc
