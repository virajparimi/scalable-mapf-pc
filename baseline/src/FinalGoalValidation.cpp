#include "FinalGoalValidation.h"

#include <vector>

namespace baseline
{

bool validate_final_goals(const Instance& instance, std::string& error)
{
	std::vector<int> final_goal_owner(instance.map_size, -1);
	const auto& goals = instance.getGoalLocations();
	for (int agent = 0; agent < static_cast<int>(goals.size()); ++agent)
	{
		if (goals[agent].empty())
		{
			error = "agent " + std::to_string(agent) + " needs at least one goal";
			return false;
		}

		const int final_goal = goals[agent].back();
		const int other = final_goal_owner[final_goal];
		if (other >= 0)
		{
			error = "agents " + std::to_string(other) + " and " + std::to_string(agent) +
				" have the same final goal, so both cannot finish there";
			return false;
		}
		final_goal_owner[final_goal] = agent;
	}
	return true;
}

} // namespace baseline
