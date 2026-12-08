#pragma once

#include "common/Instance.h"
#include "common/Preprocess.h"

#include <cstdint>
#include <string>
#include <vector>

namespace pibt_pc
{

enum class FailureKind
{
    None,
    PreprocessFailed,
    ResourceLimit,
    MaxStepsExceeded,
    CheckerRejectedSolution
};

struct Options
{
    int max_steps = -1;
    double time_limit_seconds = -1.0;
    uint64_t search_seed = 1;
};

struct Result
{
    bool success = false;
    FailureKind failure_kind = FailureKind::None;
    std::string message;
    std::vector<std::vector<int>> paths;
    std::vector<int> completion_time;
    int64_t sum_of_loss = -1;
    int64_t sum_of_costs = -1;
    double search_runtime_seconds = 0.0;
};

std::string to_string(FailureKind kind);

class Solver
{
public:
    Solver(const Instance& instance, const Options& options = Options());

    common::PreprocessResult preprocess() const;
    Result solve() const;
    Result solve(const common::PreprocessResult& preprocess) const;

private:
    const Instance& instance_;
    Options options_;
};

} // namespace pibt_pc
