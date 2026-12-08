#include "PBS.h"
#include "SpaceTimeAStar.h"
#include "LossSpaceTimeAStar.h"
#include <stack>


void PBS::printResults() const
{
  if (solution_cost >= 0) // solved
    cout << "Solved,";
  else if (solution_cost == -1) // time_out
    cout << "Timeout,";
  else if (solution_cost == -2) // no solution
    cout << "No solutions,";
  else if (solution_cost == -3) // nodes out
    cout << "Nodesout,";

  cout << solution_cost << "," << runtime << "," <<
    num_HL_expanded << "," << num_LL_expanded << "," << // HL_num_generated << "," << LL_num_generated << "," <<
    min_f_val << "," << dummy_start->g_val << "," << dummy_start->g_val + dummy_start->h_val << "," <<
    endl;
}

void PBS::printPaths() const
{
  const Instance* instance = & search_engines[0]->instance;
  for (int i = 0; i < num_of_agents; i++)
    {
      cout << "Agent " << i << " (cost =  " <<
        paths[i]->size() - 1 << "): ";

      for (int t = 0; t < paths[i]->size(); t++){
        cout << "(" << instance->getRowCoordinate(paths[i]->at(t).location) << ", " << instance->getColCoordinate(paths[i]->at(t).location) << ")@" << t;
        if (paths[i]->at(t).is_goal){
          cout << "*";
        }
        cout << "->";
      }
      cout << endl;
      for (int j = 0; j < paths[i]->timestamps.size(); j++){
        cout << "(" << instance->getRowCoordinate(search_engines[i]->goal_location[j]) << ", " << instance->getColCoordinate(search_engines[i]->goal_location[j]) << ")@" << paths[i]->timestamps[j];
        cout << "->";
      }
      cout << endl;
    }
}

inline bool PBS::is_task_a_final_one(int task){
  int agent, i;
  tie(agent, i) = id2task[task];
  return i == search_engines[agent]->goal_location.size() - 1;
}

inline bool PBS::updatePaths(CBSNode* curr)
{
  for (int i = 0; i < num_of_tasks; i++)
	{
		if ((i & 255) == 0 && deadlineReached())
			return false;
		paths[i] = &paths_found_initially[i];
	}
	vector<bool> updated(num_of_tasks, false);  // initialized for false

	while (curr != nullptr)
	    {
	      if (deadlineReached())
	        return false;
      for (auto it = curr->paths.begin(); it != curr->paths.end(); ++it)
        {
          if (!updated[it->first])
            {
              paths[it->first] = &(it->second);
              updated[it->first] = true;
            }
        }
	      curr = curr->parent;
	    }
	return true;
}


PBS::PBS(const Instance& instance, int screen,
	PathCostFunction selected_path_cost_function):
CBS(instance, false, heuristics_type::ZERO, screen,
	selected_path_cost_function)
{
  this->screen = screen;
  this->focal_w = 1;
  this->num_of_agents = instance.getDefaultNumberOfAgents();
  // mdd_helper(initial_constraints, search_engines),
	clock_t t = clock();

	for (SingleAgentSolver* engine : search_engines)
		delete engine;
	search_engines.assign(num_of_agents, nullptr);
  idbase.resize(num_of_agents, 0);

	for (int i = 0; i < num_of_agents; i++)
	{
		search_engines[i] = path_cost_function == PathCostFunction::SumOfLoss
			? static_cast<SingleAgentSolver*>(
				new LossMultiLabelSpaceTimeAStar(instance, i))
			: static_cast<SingleAgentSolver*>(
				new MultiLabelSpaceTimeAStar(instance, i));
    for (int j = 0; j < search_engines[i]->goal_location.size(); j++){
      id2task.push_back({i, j});
    }
    if (i != 0){
      idbase[i] = idbase[i - 1] + search_engines[i - 1]->goal_location.size();
    }
	}

  // initialize priorities
	for (int i = 0; i < num_of_agents; i++)
    {
      for (int j = 1; j < search_engines[i]->goal_location.size(); j++){
        initial_priorities.push_back({task2id({i, j - 1}), task2id({i, j}), -1, -1, constraint_type::GPRIORITY});
      }
    }
  for (int i = 0; i < instance.temporal_cons.size(); i++){
    if (instance.temporal_cons[i].empty()){
      continue;
    }
    int from_agent = i / num_of_agents;
    int to_agent = i % num_of_agents;
    for (auto landmarks: instance.temporal_cons[i]){
      int from_landmark = landmarks.first;
      int to_landmark = landmarks.second;
      if (screen > 1)
        cout << "add " << from_agent << "(" << from_landmark << ") " << to_agent << "(" << to_landmark << ")" << endl; 
      initial_priorities.push_back({task2id({from_agent, from_landmark}), task2id({to_agent, to_landmark}), -1, -1, constraint_type::GPRIORITY});
    }
  }

  num_of_tasks = id2task.size();

	runtime_preprocessing = (double) (clock() - t) / CLOCKS_PER_SEC;

	if (screen >= 2) // print start and goals
	{
		instance.printAgents();
	}
}



bool PBS::get_adj_list(CBSNode* node, vector<vector<int>>& adj_list){
  adj_list.clear();
  adj_list.resize(num_of_tasks);
  while (node!= nullptr){
    if (deadlineReached())
      return false;
    for (auto con: node->constraints){
      int a, x, y, t;
      constraint_type type;
      tie(a, x, y, t, type) = con;
      adj_list[a].push_back(x);
    }

    node = node->parent;
  }
  return true;
}

bool PBS::get_adj_list(CBSNode* node, vector<vector<int>>& adj_list,
    vector<vector<int>>& adj_list_r){
  adj_list.clear();
  adj_list.resize(num_of_tasks);
  adj_list_r.clear();
  adj_list_r.resize(num_of_tasks);
  while (node!= nullptr){
    if (deadlineReached())
      return false;
    for (auto con: node->constraints){
      int a, x, y, t;
      constraint_type type;
      tie(a, x, y, t, type) = con;
      adj_list[a].push_back(x);
      adj_list_r[x].push_back(a);
    }

    node = node->parent;
  }
  return true;
}


bool PBS::topological_sort(vector<vector<int>>& adj_list, vector<int>& planning_order){
  planning_order.clear();
  vector<bool> closed(num_of_tasks, false);
  vector<bool> expanded(num_of_tasks, false);
  for (int i = 0 ; i < num_of_tasks; i++){
    if ((i & 255) == 0 && deadlineReached())
      return false;
    if (closed[i]){
      continue;
    }
    std::stack<int> dfs_stack;
    dfs_stack.push(i);
    while(!dfs_stack.empty()){
      if (deadlineReached())
        return false;
      auto task = dfs_stack.top();
      dfs_stack.pop();
      if (closed[task]){
        continue;
      }
      if (expanded[task]){
        closed[task] = true;
        planning_order.push_back(task);
      } else {
        expanded[task] = true;
        dfs_stack.push(task);
        for (auto ch: adj_list[task]){
          if (closed[ch]){
            continue;
          }
          if (expanded[ch]){
            if (screen > 1)
              cout << "detect cycle";
            return false;
          }
          dfs_stack.push(ch);
        }
      }
    }
  }
  std::reverse(planning_order.begin(), planning_order.end());

  // toposort checker
  unordered_set<int> high;
  for (auto i: planning_order){
    if (deadlineReached())
      return false;
    for (auto j: adj_list[i]){
      if (high.find(j) != high.end()){
        if (screen > 1)
          cout << "REVERSE EDGES!" << endl;
        assert(false);
      }
    }
    high.insert(i);
  }

  assert(planning_order.size() == num_of_tasks);
  return true;
}

bool PBS::reachableSet(int source, const vector<vector<int>>& adj_list,
    unordered_set<int>& result) const
{
  result.clear();
  std::stack<int> pending({source});
  while (!pending.empty())
  {
    if (deadlineReached())
      return false;
    const int curr = pending.top();
    pending.pop();
    if (result.find(curr) != result.end()){
      continue;
    }
    result.insert(curr);
    for(auto ch: adj_list[curr]){
      if (result.find(ch) == result.end()){
        pending.push(ch);
      }
    }
  }
  return true;
}

bool PBS::build_ct(ConstraintTable& ct, int task_id,
    const vector<vector<int>>& adj_list_r){

  int agent, task;
  tie(agent, task) = id2task[task_id];
  ct.goal_location = search_engines[agent]->goal_location[task];

  unordered_set<int> high_prio_agents;
  if (!reachableSet(task_id, adj_list_r, high_prio_agents))
    return false;
  high_prio_agents.erase(task_id);

  if (screen > 1)
    cout << "Higher-priority tasks: ";
  const auto deadline_probe = [this]() { return deadlineReached(); };
  for (int i = 0; i < num_of_tasks; i++){
    if ((i & 63) == 0 && deadlineReached())
      return false;
    if (high_prio_agents.find(i) != high_prio_agents.end()){
      // int agent, task;
      tie(agent, task) = id2task[i];
      bool wait_at_goal = task == search_engines[agent]->goal_location.size() - 1;
      if (!ct.addPath(*paths[i], wait_at_goal, deadline_probe))
        return false;

      if (screen > 1)
        cout << "(" << agent << ", " << task << ") ";
      if (deadlineReached())
        return false;
    }
  }
  if (deadlineReached())
    return false;
  if (screen > 1)
    cout << endl;
  if (deadlineReached())
    return false;
  // cout << "soft cons: ";
  // for (int i = 0; i < num_of_tasks; i++){
  //   if (high_prio_agents.find(i) == high_prio_agents.end() && paths[i] != nullptr && !paths[i]->empty()){
  //     auto task = id2task[i];
  //     cout << "(" << task.first << ", " << task.second << ") ";
  //   }
  // }
  // cout << endl;

  // temporal cons
  for (auto precedent: temporal_adj_list_r[task_id]){
    if (deadlineReached())
      return false;
    assert(!paths[precedent]->empty());
	ct.length_min = max(ct.length_min,
		path_task_completion_time(*paths[precedent]) + 1);
  }
  ct.latest_timestep = max(ct.latest_timestep, ct.length_min);

  return true;
}


bool PBS::findOneConflict(int task1, int task2, bool& conflict_found){
  conflict_found = false;
  assert(paths[task1] != nullptr && !paths[task1]->empty());
  assert(paths[task2] != nullptr && !paths[task2]->empty());
  if (paths[task1]->end_time() > paths[task2]->end_time()){
    std::swap(task1, task2);
  }
  for (int t = max(paths[task1]->begin_time, paths[task2]->begin_time) + 1; t < paths[task1]->end_time() + 1; t++){
    if ((t & 255) == 0 && deadlineReached())
      return false;
    int i1 = t - paths[task1]->begin_time;
    int i2 = t - paths[task2]->begin_time;
    if (paths[task1]->at(i1).location == paths[task2]->at(i2).location){
      if (screen > 1)
        cout << "vertex conf! " << i1 << "," << i2 << endl;
      conflict_found = true;
      return true;
    }
    if (paths[task1]->at(i1 - 1).location == paths[task2]->at(i2).location && paths[task1]->at(i1).location == paths[task2]->at(i2 - 1).location){
      if (screen > 1)
        cout << "edge conf! " << i1 << ", " << i2  << endl;
      conflict_found = true;
      return true;
    }
  }
  if (is_task_a_final_one(task1)){
    int goal_loc_1 = paths[task1]->back().location;
    for (int t = max(paths[task1]->end_time(), paths[task2]->begin_time + 1); t < paths[task2]->end_time(); t++){
      if ((t & 255) == 0 && deadlineReached())
        return false;
      int i2 = t - paths[task2]->begin_time;
      if (goal_loc_1 == paths[task2]->at(i2).location){
        if (screen > 1)
          cout << "goal vertex conf!" << endl;
        conflict_found = true;
        return true;
      }
    }
  }

  return true;
}

bool PBS::generateChild(CBSNode* node, CBSNode* parent){
  if (deadlineReached())
    return false;
	clock_t t1 = clock();
  node->parent = parent;
  vector<Path*> copy(paths);
  vector<vector<int>> adj_list, adj_list_r;
  if (!get_adj_list(node, adj_list, adj_list_r))
    return false;

  // remove paths that are affected;
  unordered_set<int> affected_tasks;
  if (!reachableSet(
          std::get<1>(node->constraints.front()), adj_list, affected_tasks))
    return false;
  for (auto task:affected_tasks){
    if (deadlineReached())
      return false;
    node->paths.emplace_back(task, Path());
    paths[task] = &node->paths.back().second;
  }

  vector<int> planning_order;

  bool has_cycle = !topological_sort(adj_list, planning_order);
  if (has_cycle){
    if (screen > 1)
      cout << "cycle in priority graph" << endl;
    return false;
  }

  // cout << "after sorting" << endl;
  // for (auto task_id: planning_order){
  //   auto task = id2task[task_id];
  //   cout << "(" << task.first << ", " << task.second << ")";
  //   if (!paths[task_id]->empty()){
  //     cout << "+";
  //   }
  //   if (affected_tasks.find(task_id) != affected_tasks.end()){
  //     cout << "*";
  //   }
  //   cout << " ";
  // }
  // cout << endl;

  node->is_solution = true;

  // replanning
  for (auto i : planning_order)
    {
      if (deadlineReached())
        return false;
      int agent, task;
		ConstraintTable ct(search_engines[0]->instance.num_of_cols,
			search_engines[0]->instance.map_size);
      tie(agent, task) = id2task[i];
      if (paths[i]->empty()){
        if (screen > 1)
          cout << "replanning " << i << endl;
        int start_time = 0;

        if (task != 0){
          assert(!paths[task2id({agent, task - 1})]->empty());
		  start_time = path_task_completion_time(
			  *paths[task2id({agent, task - 1})]);
        }

        if (screen > 1)
          cout << "plan for " << agent << "(" << task << ")"<< endl;
        if (!build_ct(ct, i, adj_list_r))
          return false;

        bool reuse_old_path = false;
		if (copy[i]->begin_time == start_time &&
				path_task_completion_time(*copy[i]) >= ct.length_min){
          reuse_old_path = true;
	          for (int j = 0; j + 1 < copy[i]->size(); j++){
	            if ((j & 255) == 0 && deadlineReached())
	              return false;
            int actual_t = j + copy[i]->begin_time;
            int loc = copy[i]->at(j).location;
            int next_loc = copy[i]->at(j + 1).location;
            if (ct.constrained(loc, actual_t)){
              reuse_old_path = false;
              break;
            }
            if (ct.constrained(loc, next_loc, actual_t + 1)){
              reuse_old_path = false;
              break;
            }
          }
          if (is_task_a_final_one(i)){
            if (copy[i]->end_time() < ct.getHoldingTime()){
              reuse_old_path = false;
            }
          } else {
            if (ct.constrained(ct.goal_location, copy[i]->end_time())){
              reuse_old_path = false;
            }
          }
        }

        if (reuse_old_path){
          if (screen > 1)
            cout << "reuse old path" << endl;
          *paths[i] = *copy[i];
	        }else{
	          *paths[i] = search_engines[agent]->findPathSegment(ct, start_time, task, 0);
	        }
	        if (deadlineReached())
	          return false;
        if (paths[i]->empty())
          {
            if (screen > 1)
              cout << "No path exists for agent " << agent << "(" << task << ")" << endl;
            return false;
          }
      }

      unordered_set<int> high_prio_agents;
      if (!reachableSet(i, adj_list_r, high_prio_agents))
        return false;
      high_prio_agents.erase(i);
      for (auto j: high_prio_agents){
        if (deadlineReached())
          return false;
        bool is_conf = false;
        if (!findOneConflict(i, j, is_conf))
          return false;
        if (is_conf && screen > 1){
          cout << "between " << i << " and " << j << endl;
          cout << paths[i] << " " << paths[j] << endl;
        }
        assert(! is_conf);
      }

      bool conflict_found = false;

      for (auto j : planning_order){
        if (deadlineReached())
          return false;
        if (i == j){
          break;
        }
        if (high_prio_agents.find(j) == high_prio_agents.end()){
          bool pair_conflict = false;
          if (!findOneConflict(i, j, pair_conflict))
            return false;
          if (pair_conflict){
            if (screen > 1)
              cout << "Conflict between " << i <<" and " << j << endl;
            shared_ptr<Conflict> conflict(new Conflict());
            conflict->priorityConflict(i, j);
            node->conflict = conflict;
            node->is_solution = false;
            conflict_found = true;
            break;
          }
        }
      }

      num_LL_expanded += search_engines[agent]->num_expanded;
      num_LL_generated += search_engines[agent]->num_generated;

      if (conflict_found){
        break;
      }
    }

  node->g_val = 0;
	if (path_cost_function == PathCostFunction::SumOfLoss)
		{
			for (int task = 0; task < num_of_tasks; task++)
			{
				if ((task & 255) == 0 && deadlineReached())
					return false;
			if (!paths[task]->empty())
				node->g_val += path_objective_cost(*paths[task]);
		}
	}
	else for (int i = 0; i < num_of_agents; i++ ){
    if (deadlineReached())
      return false;
    int g_i = search_engines[i]->heuristic_landmark[0];
    for (int j = 0; j < search_engines[i]->goal_location.size(); j ++ ){
      int task_id = task2id({i, j});
      if (paths[task_id]->empty()) {
        break;
      }
      g_i = paths[task_id]->end_time();
      if (j + 1 < search_engines[i]->goal_location.size()){
        g_i += search_engines[i]->heuristic_landmark[j + 1];
      }
    }
    node->g_val += g_i;
  }
  // compute g


  runtime_generate_child += (double) (clock() - t1) / CLOCKS_PER_SEC;
  return true;
}

bool PBS::generateRoot()
{
  dummy_start = new CBSNode();
  allNodes_table.push_back(dummy_start);
  dummy_start->g_val = 0;
  if (deadlineReached())
    return false;
  paths.resize(num_of_tasks, nullptr);
  for (auto con:initial_priorities){
    if (deadlineReached())
      return false;
    dummy_start->constraints.push_back(con);
  }
  vector<vector<int>> adj_list, adj_list_r;
  if (!get_adj_list(dummy_start, adj_list, adj_list_r) ||
      !get_adj_list(dummy_start, temporal_adj_list, temporal_adj_list_r))
    return false;

  // cout << "adj list:" << endl;
  // for (int i = 0; i < adj_list.size(); i++){
  //   for (auto j: adj_list[i]){
  //     cout << i << " -> " << j << endl;
  //   }
  // }

  // mdd_helper.init(num_of_agents);
  // heuristic_helper->init();

  vector<int> planning_order;

  if (!topological_sort(adj_list, planning_order))
    return false;

  // cout << "after sorting" << endl;
  // for (auto task_id: planning_order){
  //   auto task = id2task[task_id];
  //   cout << "(" << task.first << ", " << task.second << ") ";
  // }
  // cout << endl;


  // initialize paths_found_initially
  paths_found_initially.resize(num_of_tasks, Path());

  dummy_start -> is_solution = true;
  for (auto i : planning_order)
    {
      if (deadlineReached())
        return false;
      //CAT cat(dummy_start->makespan + 1);  // initialized to false
      //updateReservationTable(cat, i, *dummy_start);
      int agent, task;
      tie(agent, task) = id2task[i];
      int start_time = 0;
      if (task != 0){
        assert(!paths_found_initially[task2id({agent, task - 1})].empty());
		start_time = path_task_completion_time(
			paths_found_initially[task2id({agent, task - 1})]);
      }

      if (screen > 1)
        cout << "plan for " << agent << "(" << task << ")"<< endl;
	  ConstraintTable ct(search_engines[0]->instance.num_of_cols,
		  search_engines[0]->instance.map_size);
      if (!build_ct(ct, i, adj_list_r))
        return false;

      paths_found_initially[i] = search_engines[agent]->findPathSegment(ct, start_time, task, 0);
      if (deadlineReached())
        return false;
      if (paths_found_initially[i].empty())
        {
          if (screen > 1)
            cout << "No path exists for agent " << agent << "(" << task << ")" << endl;
          return false;
        }
      paths[i] = &paths_found_initially[i];

      unordered_set<int> high_prio_agents;
      if (!reachableSet(i, adj_list_r, high_prio_agents))
        return false;
      high_prio_agents.erase(i);
      for (auto j: high_prio_agents){
        bool is_conflict = false;
        if (!findOneConflict(i, j, is_conflict))
          return false;
        assert(!is_conflict);
      }

      bool conflict_found = false;

      for (auto j : planning_order){
        if (deadlineReached())
          return false;
        if (i == j){
          break;
        }
        if (high_prio_agents.find(j) == high_prio_agents.end()){
          bool pair_conflict = false;
          if (!findOneConflict(i, j, pair_conflict))
            return false;
          if (pair_conflict){
            if (screen > 1)
              cout << "Conflict between " << i <<" and " << j << endl;
            shared_ptr<Conflict> conflict(new Conflict());
            conflict->priorityConflict(i, j);
            dummy_start->conflict = conflict;
            dummy_start->is_solution = false;
            conflict_found = true;
          }
        }
      }

      // dummy_start->makespan = max(dummy_start->makespan, paths_found_initially[i].size() - 1);
      // dummy_start->g_val += (int) paths_found_initially[i].size() - 1;
      num_LL_expanded += search_engines[agent]->num_expanded;
      num_LL_generated += search_engines[agent]->num_generated;

      if (conflict_found){
        break;
      }
    }

  for (int i = 0; i < num_of_tasks; i++){
    if ((i & 255) == 0 && deadlineReached())
      return false;
    paths[i] = &paths_found_initially[i];
  }

  // generate dummy start and update data structures
  dummy_start->h_val = 0;
  dummy_start->depth = 0;
  // dummy_start->open_handle = open_list.push(dummy_start);
  // dummy_start->focal_handle = focal_list.push(dummy_start);

  num_HL_generated++;
  dummy_start->time_generated = num_HL_generated;
  // we don't need to use findConflicts in PBS?
  // findConflicts(*dummy_start);

  // We didn't compute the node-selection tie-breaking value for the root node
  // since it does not need it.
  // min_f_val = max(min_f_val, (double) dummy_start->g_val);
  // focal_list_threshold = min_f_val * focal_w;

  if (screen >= 2) // print start and goals
  {
    // printPaths();
  }

  dummy_start->g_val += 0;
	if (path_cost_function == PathCostFunction::SumOfLoss)
		{
			for (int task = 0; task < num_of_tasks; task++)
			{
				if ((task & 255) == 0 && deadlineReached())
					return false;
			if (!paths[task]->empty())
				dummy_start->g_val += path_objective_cost(*paths[task]);
		}
	}
	else for (int i = 0; i < num_of_agents; i++ ){
    if (deadlineReached())
      return false;
    int g_i = search_engines[i]->heuristic_landmark[0];
    for (int j = 0; j < search_engines[i]->goal_location.size(); j ++ ){
      int task_id = task2id({i, j});
      if (paths[task_id]->empty()) {
        break;
      }
      g_i = paths[task_id]->end_time();
      if (j + 1 < search_engines[i]->goal_location.size()){
        g_i += search_engines[i]->heuristic_landmark[j + 1];
      }
    }
    dummy_start->g_val += g_i;
  }
  // compute g
  return true;
}


bool PBS::solve(double time_limit, int cost_lowerbound, int cost_upperbound)
{
	this->min_f_val = cost_lowerbound;
	this->cost_upperbound = cost_upperbound;
	this->time_limit = time_limit;

	if (screen > 0) // 1 or 2
	{
		string name = getSolverName();
		name.resize(35, ' ');
		cout << name << ": ";
	}
		// set timer
		start = std::chrono::steady_clock::now();
		search_deadline_enabled = time_limit >= 0;
		if (search_deadline_enabled)
		{
			search_deadline = start +
				std::chrono::duration_cast<std::chrono::steady_clock::duration>(
					std::chrono::duration<double>(time_limit));
			for (SingleAgentSolver* engine : search_engines)
				engine->setSearchDeadline(search_deadline);
		}
		else
		{
			for (SingleAgentSolver* engine : search_engines)
				engine->clearSearchDeadline();
		}

  // print constraints;
  if (screen > 1)
    cout << "temporal cons:" << endl;
  for (auto cons: initial_priorities){
		if (deadlineReached())
			break;
		int a, x, y, t;
		constraint_type type;
		tie(a, x, y, t, type) = cons;
    auto task_from = id2task[a];
    auto task_to = id2task[x];
    if (screen > 1)
      cout << "precedence from " << task_from.first << "(" << task_from.second <<") to " << task_to.first << "(" << task_to.second << ")" << endl;
  }


	const bool root_generated = generateRoot();
	runtime = elapsedSearchRuntime();
	if (searchTimeLimitReached())
	{
		solution_cost = -1;
		solution_found = false;
	}
	else if (!root_generated)
	{
		solution_cost = -2;
		solution_found = false;
	}
  else if (dummy_start->is_solution){
    if (!deadlineReached() && join_paths())
    {
      solution_found = true;
      solution_cost = dummy_start->g_val;
      goal_node = dummy_start;
      runtime = elapsedSearchRuntime();
    }
    else
    {
      solution_cost = -1;
      solution_found = false;
    }
  }

  std::stack<CBSNode*> dfs_stack;
  if (root_generated)
    dfs_stack.push(dummy_start);

	while (!dfs_stack.empty() && !solution_found && solution_cost != -1)
	{
		// updateFocalList();
		// if (min_f_val >= cost_upperbound)
		// {
		// 	solution_cost = (int) min_f_val;
		// 	solution_found = false;
		// 	break;
		// }
		runtime = elapsedSearchRuntime();
		if (searchTimeLimitReached() || num_HL_expanded > node_limit)
		{  // time/node out
			solution_cost = -1;
			solution_found = false;
			break;
		}
		CBSNode* curr = dfs_stack.top();
		dfs_stack.pop();
		// open_list.erase(curr->open_handle);
		// takes the paths_found_initially and UPDATE all constrained paths found for agents from curr to dummy_start (and lower-bounds)
		if (!updatePaths(curr))
		{
			solution_cost = -1;
			solution_found = false;
			break;
		}

		if (screen > 1)
			cout << endl << "Pop " << *curr << endl;

		//Expand the node
		num_HL_expanded++;
		curr->time_expanded = num_HL_expanded;
    CBSNode* child[2] = { new CBSNode(), new CBSNode() };

    // curr->conflict = chooseConflict(*curr);
    
    child[0]->constraints = curr->conflict->constraint1;
    child[1]->constraints = curr->conflict->constraint2;

    if (screen > 1)
      cout << "	Expand " << *curr << endl <<
        "	on " << *(curr->conflict) << endl;

    bool solved[2] = { false, false };
    bool expansion_timed_out = false;
    vector<Path*> copy(paths);

    for (int i = 0; i < 2; i++)
			{
					if (deadlineReached())
				{
					expansion_timed_out = true;
					break;
				}
				if (i > 0)
					paths = copy;
				solved[i] = generateChild(child[i], curr);
					if (deadlineReached())
				{
					expansion_timed_out = true;
					break;
				}
				if (!solved[i])
          {
            if (screen > 1)
              cout << "gen child " << i << " failed" << endl;
            delete child[i];
            child[i] = nullptr;
            continue;
          }
					if (child[i]->is_solution) //no conflicts
	          {// found a solution (and finish the while look)
	            if (!updatePaths(child[i]) || !join_paths())
	            {
	              expansion_timed_out = true;
	              solution_cost = -1;
	              solution_found = false;
	              break;
	            }
	            solution_found = true;
	            solution_cost = child[i]->g_val;
	            goal_node = child[i];
	            runtime = elapsedSearchRuntime();
	            break;
          }
			}
    if (expansion_timed_out)
      {
        solution_cost = -1;
        solution_found = false;
        for (int i = 0; i < 2; ++i)
          {
            delete child[i];
            child[i] = nullptr;
          }
        curr->clear();
        break;
      }
    // if (solved[0] && solved[1]){
    //   if (child[0]->g_val < child[1]->g_val){
    //     std::swap(child[0], child[1]);
    //   }
    // }

	    for (int i = 0; i < 2; i++)
	      {
	        if (solved[i])
          {
            // pushNode(child[i]);
            num_HL_generated++;
            child[i]->time_generated = num_HL_generated;
            dfs_stack.push(child[i]);
            if (screen > 1)
              {
                cout << "		Generate " << *child[i] << endl;
	              }
	          }
	        else if (child[i] != nullptr)
	          {
	            delete child[i];
	            child[i] = nullptr;
	          }
	      }
		curr->clear();
	}  // end of while loop


		if (!solution_found)
			runtime = elapsedSearchRuntime();
		for (SingleAgentSolver* engine : search_engines)
			engine->clearSearchDeadline();
		search_deadline_enabled = false;
	if (solution_found && !validateSolution())
	{
		cout << "Solution invalid!!!" << endl;
		printPaths();
		exit(-1);
	}

	if (screen > 0){ // 1 or 2
		printResults();
    if (solution_found){
      printPaths();
    }
  }
	return solution_found;
}


string PBS::getSolverName() const
{
  return "PBS";
}

bool PBS::join_paths(){
  if (screen > 1)
    cout << "join path" << endl;
  joined_paths.resize(num_of_agents);
  for (int i = 0; i < num_of_agents; i ++){
    if (deadlineReached())
      return false;
    for (int j = 0; j < search_engines[i]->goal_location.size(); j++){
      if (deadlineReached())
        return false;
      int task_id = task2id({i, j});
      if (j == 0){
        joined_paths[i].path.push_back(paths[task_id]->front());
      }

      assert(joined_paths[i].size() - 1 == paths[task_id]->begin_time);
      for (int k = 1; k < paths[task_id]->size(); k++){
        joined_paths[i].path.push_back(paths[task_id]->at(k));
      }
	  joined_paths[i].timestamps.push_back(
		  path_task_completion_time(*paths[task_id]));
	  joined_paths[i].cost = joined_paths[i].cost < 0
		  ? path_objective_cost(*paths[task_id])
		  : joined_paths[i].cost + path_objective_cost(*paths[task_id]);
    }
  }
  paths.resize(num_of_agents);
  for (int i = 0 ; i < num_of_agents; i++){
	if ((i & 255) == 0 && deadlineReached())
		return false;
	joined_paths[i].task_completion_time = joined_paths[i].timestamps.empty()
		? -1 : joined_paths[i].timestamps.back();
    paths[i] = & joined_paths[i];
  }
  return true;
}



PBS::~PBS(){
	releaseNodes();
	mdd_helper.clear();
}
