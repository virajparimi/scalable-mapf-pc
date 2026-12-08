#pragma once

#include "SingleAgentSolver.h"

// Low-level search for mobile-return MAPF-PC under sum of loss. Event progress
// is explicit, final completion is first eligible, and an agent may leave and
// return after completing its final event. Time and objective cost are separate.
class LossMultiLabelSpaceTimeAStar : public SingleAgentSolver
{
public:
	Path findPath(const CBSNode& node,
		const ConstraintTable& initial_constraints,
		const vector<Path*>& paths, int agent, int lower_bound) override;

	Path findPathSegment(ConstraintTable& constraint_table,
		int start_time, int stage, int lowerbound) override;

	int getTravelTime(int start, int end,
		const ConstraintTable& constraint_table, int upper_bound) override;

	string getName() const override { return "LossMLAStar"; }

	explicit LossMultiLabelSpaceTimeAStar(const Instance& instance, int agent) :
		SingleAgentSolver(instance, agent) {}

private:
	vector<int> chain_suffix() const;
	int whole_path_heuristic(int progress, int location,
		const vector<int>& suffix) const;
};
