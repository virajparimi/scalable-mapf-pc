#include "LossSpaceTimeAStar.h"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <limits>
#include <queue>
#include <unordered_map>
#include <vector>

namespace
{

struct LossNode
{
	int location = -1;
	int progress = 0;
	int time_key = 0;
	int depth = 0;
	int g = 0;
	int h = 0;
	int conflicts = 0;
	uint64_t serial = 0;
	LossNode* parent = nullptr;
	vector<int> timestamps;
};

struct LossNodeKey
{
	int location;
	int progress;
	int time_key;

	bool operator==(const LossNodeKey& other) const
	{
		return location == other.location && progress == other.progress &&
			time_key == other.time_key;
	}
};

struct LossNodeKeyHash
{
	size_t operator()(const LossNodeKey& key) const
	{
		size_t seed = std::hash<int>()(key.location);
		seed ^= std::hash<int>()(key.progress) + 0x9e3779b9 + (seed << 6) +
			(seed >> 2);
		seed ^= std::hash<int>()(key.time_key) + 0x9e3779b9 + (seed << 6) +
			(seed >> 2);
		return seed;
	}
};

struct LossNodeWorse
{
	bool operator()(const LossNode* lhs, const LossNode* rhs) const
	{
		const int lhs_f = lhs->g + lhs->h;
		const int rhs_f = rhs->g + rhs->h;
		if (lhs_f != rhs_f)
			return lhs_f > rhs_f;
		if (lhs->conflicts != rhs->conflicts)
			return lhs->conflicts > rhs->conflicts;
		if (lhs->timestamps != rhs->timestamps)
			return rhs->timestamps < lhs->timestamps;
		if (lhs->depth != rhs->depth)
			return lhs->depth > rhs->depth;
		return lhs->serial > rhs->serial;
	}
};

bool improves(const LossNode& candidate, const LossNode& incumbent)
{
	if (candidate.g != incumbent.g)
		return candidate.g < incumbent.g;
	if (candidate.conflicts != incumbent.conflicts)
		return candidate.conflicts < incumbent.conflicts;
	if (candidate.timestamps != incumbent.timestamps)
		return candidate.timestamps < incumbent.timestamps;
	return candidate.depth < incumbent.depth;
}

int saturating_add(int lhs, int rhs)
{
	if (lhs >= MAX_TIMESTEP || rhs >= MAX_TIMESTEP ||
		lhs > MAX_TIMESTEP - rhs)
		return MAX_TIMESTEP;
	return lhs + rhs;
}

Path reconstruct_path(const LossNode* goal, int begin_time)
{
	Path path;
	path.begin_time = begin_time;
	path.cost = goal->g;
	path.timestamps = goal->timestamps;
	path.task_completion_time = path.timestamps.empty()
		? -1 : path.timestamps.back();
	path.path.resize(goal->depth + 1);
	const LossNode* current = goal;
	while (current != nullptr)
	{
		PathEntry& entry = path.path[current->depth];
		entry.location = current->location;
		entry.mdd_width = 0;
		entry.is_goal = current->parent != nullptr &&
			current->progress > current->parent->progress;
		current = current->parent;
	}
	return path;
}

int dynamic_boundary(const ConstraintTable& table, int holding_time)
{
	return std::max(1, std::max(holding_time,
		std::max(table.latest_timestep, table.cat_size)));
}

int conflict_count(const ConstraintTable& table, int from, int to, int time)
{
	if (table.cat_size <= 0)
		return 0;
	return table.getNumOfConflictsForStep(from, to, time);
}

} // namespace

vector<int> LossMultiLabelSpaceTimeAStar::chain_suffix() const
{
	vector<int> suffix(goal_location.size(), 0);
	for (int stage = static_cast<int>(goal_location.size()) - 2;
		 stage >= 0; stage--)
	{
		const int distance = my_heuristic[stage + 1][goal_location[stage]];
		suffix[stage] = saturating_add(std::max(1, distance), suffix[stage + 1]);
	}
	return suffix;
}

int LossMultiLabelSpaceTimeAStar::whole_path_heuristic(
	int progress, int location, const vector<int>& suffix) const
{
	if (goal_location.empty())
		return 0;
	if (progress >= static_cast<int>(goal_location.size()))
		return my_heuristic.back()[location];
	return saturating_add(
		std::max(1, my_heuristic[progress][location]), suffix[progress]);
}

Path LossMultiLabelSpaceTimeAStar::findPath(
	const CBSNode& node, const ConstraintTable& initial_constraints,
	const vector<Path*>& paths, int agent, int lower_bound)
{
	(void) lower_bound;
	num_expanded = 0;
	num_generated = 0;
	Path empty;
	if (searchDeadlineExceeded())
		return empty;
	if (goal_location.empty())
		return empty;

	clock_t build_start = clock();
	ConstraintTable table(initial_constraints);
	const auto deadline_probe = [this]() { return searchDeadlineExceeded(); };
	if (!table.build(node, agent, static_cast<int>(goal_location.size()),
		deadline_probe))
		return empty;
	runtime_build_CT = static_cast<double>(clock() - build_start) / CLOCKS_PER_SEC;
	if (searchDeadlineExceeded())
		return empty;
	if (table.length_min >= MAX_TIMESTEP ||
		table.length_min > table.length_max || table.constrained(start_location, 0))
		return empty;
	build_start = clock();
	if (!table.buildCAT(agent, paths, node.makespan + 1, deadline_probe))
		return empty;
	runtime_build_CAT = static_cast<double>(clock() - build_start) / CLOCKS_PER_SEC;
	if (searchDeadlineExceeded())
		return empty;

	const vector<int> suffix = chain_suffix();
	const int holding_time = table.getHoldingTime();
	const int boundary = dynamic_boundary(table, holding_time);
	std::priority_queue<LossNode*, vector<LossNode*>, LossNodeWorse> open;
	std::unordered_map<LossNodeKey, LossNode*, LossNodeKeyHash> best;
	std::deque<LossNode> allocated;
	uint64_t serial = 0;

	allocated.emplace_back();
	LossNode* root = &allocated.back();
	root->location = start_location;
	root->serial = serial++;
	if (start_location == goal_location[0] && table.g_goal_time[0] < 0 &&
		0 <= table.leq_goal_time[0])
	{
		root->progress = 1;
		root->timestamps.push_back(0);
	}
	root->h = whole_path_heuristic(root->progress, root->location, suffix);
	open.push(root);
	best[{root->location, root->progress, root->time_key}] = root;
	num_generated++;

	LossNode* goal = nullptr;
	while (!open.empty())
	{
		if (searchDeadlineExceeded())
			break;
		LossNode* current = open.top();
		open.pop();
		const auto current_best = best.find(
			{current->location, current->progress, current->time_key});
		if (current_best == best.end() || current_best->second != current)
			continue;
		num_expanded++;

		if (current->progress == static_cast<int>(goal_location.size()) &&
			current->location == goal_location.back() &&
			current->depth >= holding_time)
		{
			goal = current;
			break;
		}
		if (current->depth >= table.length_max)
			continue;

		list<int> next_locations = instance.getNeighbors(current->location);
		next_locations.push_back(current->location);
		for (int next_location : next_locations)
		{
			if (current->depth >= boundary && next_location == current->location)
				continue;
			const int next_time = current->depth + 1;
			if (table.constrained(next_location, next_time) ||
				table.constrained(current->location, next_location, next_time))
				continue;

			LossNode candidate;
			candidate.location = next_location;
			candidate.progress = current->progress;
			candidate.time_key = std::min(next_time, boundary);
			candidate.depth = next_time;
			candidate.parent = current;
			candidate.timestamps = current->timestamps;
			candidate.conflicts = current->conflicts +
				conflict_count(table, current->location, next_location, next_time);

			if (candidate.progress < static_cast<int>(goal_location.size()) &&
				next_location == goal_location[candidate.progress] &&
				table.g_goal_time[candidate.progress] < next_time &&
				next_time <= table.leq_goal_time[candidate.progress])
			{
				candidate.timestamps.push_back(next_time);
				candidate.progress++;
			}
			if (candidate.progress < static_cast<int>(goal_location.size()) &&
				table.leq_goal_time[candidate.progress] <= next_time)
				continue;

			const bool free_rest =
				current->progress == static_cast<int>(goal_location.size()) &&
				candidate.progress == static_cast<int>(goal_location.size()) &&
				current->location == goal_location.back() &&
				next_location == goal_location.back();
			candidate.g = current->g + (free_rest ? 0 : 1);
			candidate.h = whole_path_heuristic(
				candidate.progress, next_location, suffix);
			if (candidate.h >= MAX_TIMESTEP)
				continue;
			candidate.serial = serial++;

			const LossNodeKey key = {
				candidate.location, candidate.progress, candidate.time_key};
			const auto found = best.find(key);
			if (found != best.end() && !improves(candidate, *found->second))
				continue;
			allocated.push_back(candidate);
			LossNode* inserted = &allocated.back();
			best[key] = inserted;
			open.push(inserted);
			num_generated++;
		}
	}

	Path result;
	if (goal != nullptr)
		result = reconstruct_path(goal, 0);
	open = decltype(open)();
	best.clear();
	allocated.clear();
	return result;
}

Path LossMultiLabelSpaceTimeAStar::findPathSegment(
	ConstraintTable& table, int start_time, int stage, int lowerbound)
{
	(void) lowerbound;
	num_expanded = 0;
	num_generated = 0;
	Path empty;
	if (searchDeadlineExceeded())
		return empty;
	if (stage < 0 || stage >= static_cast<int>(goal_location.size()))
		return empty;
	const bool final_stage = stage + 1 == static_cast<int>(goal_location.size());
	const int target = goal_location[stage];
	const int start = stage == 0 ? start_location : goal_location[stage - 1];
	const int holding_time = final_stage ? table.getHoldingTime() : table.length_min;
	const int boundary = dynamic_boundary(table, holding_time);

	std::priority_queue<LossNode*, vector<LossNode*>, LossNodeWorse> open;
	std::unordered_map<LossNodeKey, LossNode*, LossNodeKeyHash> best;
	std::deque<LossNode> allocated;
	uint64_t serial = 0;
	allocated.emplace_back();
	LossNode* root = &allocated.back();
	root->location = start;
	root->depth = 0;
	root->time_key = std::min(start_time, boundary);
	root->serial = serial++;
	if (stage == 0 && start_time == 0 && start == target &&
		start_time >= table.length_min)
	{
		root->progress = 1;
		root->timestamps.push_back(start_time);
	}
	root->h = root->progress ? (final_stage ? my_heuristic[stage][start] : 0)
		: my_heuristic[stage][start];
	open.push(root);
	best[{root->location, root->progress, root->time_key}] = root;
	num_generated++;

	LossNode* goal = nullptr;
	while (!open.empty())
	{
		if (searchDeadlineExceeded())
			break;
		LossNode* current = open.top();
		open.pop();
		const auto current_best = best.find(
			{current->location, current->progress, current->time_key});
		if (current_best == best.end() || current_best->second != current)
			continue;
		num_expanded++;
		const int absolute_time = start_time + current->depth;
		if (current->progress == 1 && current->location == target &&
			(!final_stage || absolute_time >= holding_time))
		{
			goal = current;
			break;
		}
		if (absolute_time >= table.length_max)
			continue;

		list<int> next_locations = instance.getNeighbors(current->location);
		next_locations.push_back(current->location);
		for (int next_location : next_locations)
		{
			if (absolute_time >= boundary && next_location == current->location)
				continue;
			const int next_absolute_time = absolute_time + 1;
			if (table.constrained(next_location, next_absolute_time) ||
				table.constrained(current->location, next_location,
					next_absolute_time))
				continue;
			LossNode candidate;
			candidate.location = next_location;
			candidate.progress = current->progress;
			candidate.time_key = std::min(next_absolute_time, boundary);
			candidate.depth = current->depth + 1;
			candidate.parent = current;
			candidate.timestamps = current->timestamps;
			if (!candidate.progress && next_location == target &&
				next_absolute_time >= table.length_min)
			{
				candidate.progress = 1;
				candidate.timestamps.push_back(next_absolute_time);
			}
			const bool free_rest = final_stage && current->progress == 1 &&
				candidate.progress == 1 && current->location == target &&
				next_location == target;
			candidate.g = current->g + (free_rest ? 0 : 1);
			candidate.h = candidate.progress
				? (final_stage ? my_heuristic[stage][next_location] : 0)
				: my_heuristic[stage][next_location];
			candidate.serial = serial++;
			const LossNodeKey key = {
				candidate.location, candidate.progress, candidate.time_key};
			const auto found = best.find(key);
			if (found != best.end() && !improves(candidate, *found->second))
				continue;
			allocated.push_back(candidate);
			LossNode* inserted = &allocated.back();
			best[key] = inserted;
			open.push(inserted);
			num_generated++;
		}
	}

	Path result;
	if (goal != nullptr)
		result = reconstruct_path(goal, start_time);
	open = decltype(open)();
	best.clear();
	allocated.clear();
	return result;
}

int LossMultiLabelSpaceTimeAStar::getTravelTime(
	int start, int end, const ConstraintTable& constraint_table, int upper_bound)
{
	(void) constraint_table;
	const int distance = compute_heuristic(start, end);
	return distance < upper_bound ? distance : MAX_TIMESTEP;
}
