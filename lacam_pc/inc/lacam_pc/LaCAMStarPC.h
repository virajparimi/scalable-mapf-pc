#pragma once

#include "lacam_pc/LaCAMPC.h"

#include <cstdint>
#include <vector>

namespace lacam_pc
{

enum class RemainingHeuristic
{
    StaticChain,
    ResidualSTN
};

struct IncumbentRecord
{
    double elapsed_seconds = 0.0;
    int64_t loss = -1;
};

struct StarOptions
{
    uint64_t search_seed = 1;
    double time_limit_seconds = -1.0;
    RemainingHeuristic remaining_heuristic = RemainingHeuristic::ResidualSTN;
};

struct StarStats
{
    int64_t first_incumbent = -1;
    double time_to_first_incumbent_seconds = -1.0;
    uint64_t successors_generated = 0;
    uint64_t low_level_nodes_expanded = 0;
    double stn_total_seconds = 0.0;
    std::vector<IncumbentRecord> incumbent_history;
};

struct StarResult
{
    Result solution;
    bool optimal = false;
    StarStats stats;
};

class StarSolver
{
public:
    StarSolver(const Instance& instance, const StarOptions& options = StarOptions());

    common::PreprocessResult preprocess() const;
    StarResult solve() const;
    StarResult solve(const common::PreprocessResult& preprocess) const;

private:
    const Instance& instance_;
    StarOptions options_;
};

} // namespace lacam_pc
