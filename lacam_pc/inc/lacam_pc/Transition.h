#pragma once

#include "lacam_pc/State.h"
#include "common/EventGraph.h"

#include <vector>

namespace lacam_pc
{

struct TransitionResult
{
    State state;
    std::vector<int> advanced_events;
};

TransitionResult advance_state(
    const State& parent,
    const std::vector<int>& next_pos,
    const common::EventGraph& graph);

bool is_goal(const State& state, const common::EventGraph& graph);

} // namespace lacam_pc
