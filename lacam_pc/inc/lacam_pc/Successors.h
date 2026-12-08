#pragma once

#include "common/Instance.h"
#include "lacam_pc/SpatialPIBT.h"
#include "lacam_pc/State.h"
#include "lacam_pc/Transition.h"
#include "common/Preprocess.h"

#include <cstdint>
#include <deque>
#include <functional>
#include <random>
#include <vector>

namespace lacam_pc
{

struct Constraint
{
    int agent = -1;
    int vertex = -1;
};

// A constraint-tree node fixes the next vertex of the first agents in the order.
struct LowLevelNode
{
    std::vector<Constraint> constraints;
};

// A priority grows by one each step its agent is away from its target and drops back
// to its fractional part when the agent arrives. Completing a goal resets it to
// distance / scale.
std::vector<double> initial_priorities(
    const common::PreprocessResult& preprocess,
    const State& state,
    double scale);
std::vector<double> update_priorities(
    const common::PreprocessResult& preprocess,
    const State& parent,
    const State& child,
    const std::vector<double>& parent_priorities,
    double scale);

// Agents with unfinished goals come first, by donated priority. Ready agents break ties
// ahead of blocked ones. The rest follow by status and their own priority.
std::vector<int> agent_order(
    const common::PreprocessResult& preprocess,
    const State& state,
    const std::vector<double>& priorities);

// Adds one child per move of the next unconstrained agent, in random order.
void expand_constraint_tree(
    const Instance& instance,
    const State& state,
    const std::vector<int>& order,
    const LowLevelNode& low,
    std::mt19937& rng,
    std::deque<LowLevelNode>& constraint_tree);

// Constraints fix some agents' next vertices. PIBT fills in the rest unless every agent is fixed.
StepResult generate_successor(
    const Instance& instance,
    const common::PreprocessResult& preprocess,
    const State& state,
    const std::vector<int>& order,
    const LowLevelNode& low,
    uint64_t search_seed,
    bool use_hindrance,
    std::mt19937& rng,
    const std::function<bool()>& time_is_up,
    TransitionResult& successor);

} // namespace lacam_pc
