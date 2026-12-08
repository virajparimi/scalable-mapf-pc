#pragma once

#include "lacam_pc/State.h"
#include "common/Preprocess.h"

#include <cstdint>
#include <functional>
#include <vector>

namespace lacam_pc
{

enum class StepResult
{
    Planned,
    NoValidMove,
    OutOfTime
};

// One PIBT step that keeps the moves fixed by the constraint tree. On large maps a single
// step can take minutes, so it checks the time limit at every recursive call.
StepResult plan_next_positions(
    const Instance& instance,
    const common::PreprocessResult& preprocess,
    const State& state,
    const std::vector<int>& constrained_next_pos,
    const std::vector<int>& agent_order,
    uint64_t search_seed,
    uint64_t tie_break_context,
    bool use_hindrance,
    const std::function<bool()>& time_is_up,
    std::vector<int>& next_pos);

bool valid_joint_move(
    const Instance& instance,
    const std::vector<int>& pos,
    const std::vector<int>& next_pos);

} // namespace lacam_pc
