#pragma once

#include "lacam_pc/State.h"
#include "common/Preprocess.h"

#include <cstdint>
#include <vector>

namespace lacam_pc
{

// The loss of one joint move: each agent pays 1 unless it has completed all its goals
// and stays at its final goal.
int64_t transition_loss(
    const common::EventGraph& graph,
    const State& source,
    const State& destination);

// Remaining-chain bound: each agent's distance to its next goal plus the
// remaining legs of its own goal sequence.
class ChainBound
{
public:
    explicit ChainBound(const common::PreprocessResult& preprocess);

    int64_t evaluate(const State& state) const;

private:
    const common::PreprocessResult& preprocess_;
    std::vector<std::vector<int64_t>> remaining_legs_;
};

// Residual-STN bound: earliest completion times of the unfinished goals, where
// each agent's own legs take their travel time and each precedence edge takes one step.
class ResidualSTNBound
{
public:
    explicit ResidualSTNBound(const common::PreprocessResult& preprocess);

    int64_t evaluate(const State& state);

private:
    struct Edge
    {
        int to = -1;
        int lag = 0;
    };

    const common::PreprocessResult& preprocess_;
    std::vector<int> topological_order_;
    std::vector<std::vector<Edge>> outgoing_;
    std::vector<int64_t> earliest_;
};

} // namespace lacam_pc
