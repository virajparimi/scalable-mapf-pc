#include "BaselineRun.h"

int main(int argc, char** argv)
{
    return run_baseline<CBS>(argc, argv, "CBS-PC", [](const Instance& instance, int screen) {
        std::unique_ptr<CBS> solver(new CBS(
            instance, false, heuristics_type::ZERO, screen, PathCostFunction::SumOfLoss));
        solver->setDisjointSplitting(false);
        solver->setBypass(false);
        solver->setTargetReasoning(false);
        solver->setConflictSelectionRule(conflict_selection::RANDOM);
        solver->setNodeSelectionRule(node_selection::NODE_RANDOM);
        solver->setPrioritizeConflicts(false);
        solver->setRectangleReasoning(false);
        solver->setCorridorReasoning(false);
        solver->setMutexReasoning(mutex_strategy::N_MUTEX);
        return solver;
    });
}
