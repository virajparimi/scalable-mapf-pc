#include "common/RunOutput.h"
#include "lacam_pc/LaCAMStarPC.h"

#include <boost/program_options.hpp>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{

void save_incumbent_history(
    const std::string& path,
    const std::vector<lacam_pc::IncumbentRecord>& history)
{
    std::ofstream output(path);
    if (!output)
        throw std::runtime_error("cannot open incumbent history: " + path);
    output << "elapsed_seconds,loss\n";
    for (const lacam_pc::IncumbentRecord& record : history)
        output << std::setprecision(17) << record.elapsed_seconds << "," << record.loss << "\n";
}

} // namespace

int main(int argc, char** argv)
{
    namespace po = boost::program_options;
    po::options_description description("LaCAM*-PC options");
    description.add_options()
        ("help,h", "show this help")
        ("map,m", po::value<std::string>()->required(), "map file")
        ("agents,a", po::value<std::string>()->required(), "instance file")
        ("agentNum,k", po::value<int>()->required(), "number of agents")
        ("output,o", po::value<std::string>(), "append a result row to this CSV file")
        ("savePaths", po::value<std::string>(), "write the solution to this file")
        ("screen,s", po::value<bool>()->default_value(true), "print the result (0 or 1)")
        ("seed", po::value<uint64_t>()->default_value(1), "random seed")
        ("timeLimit,t", po::value<double>()->default_value(-1.0),
            "search time limit in seconds (-1 for none)")
        ("incumbentHistory", po::value<std::string>(),
            "write the time and loss of every improved solution to this file")
        ("remainingHeuristic", po::value<std::string>()->default_value("residual_stn"),
            "lower bound on the remaining loss: residual_stn or static_chain");

    try
    {
        po::variables_map values;
        po::store(po::parse_command_line(argc, argv, description), values);
        if (values.count("help"))
        {
            std::cout << description << std::endl;
            return 0;
        }
        po::notify(values);

        lacam_pc::StarOptions options;
        options.search_seed = values["seed"].as<uint64_t>();
        options.time_limit_seconds = values["timeLimit"].as<double>();
        const std::string heuristic = values["remainingHeuristic"].as<std::string>();
        if (heuristic == "static_chain")
            options.remaining_heuristic = lacam_pc::RemainingHeuristic::StaticChain;
        else if (heuristic != "residual_stn")
            throw std::runtime_error("remainingHeuristic must be residual_stn or static_chain");
        if (!std::isfinite(options.time_limit_seconds) ||
            options.time_limit_seconds < -1.0)
            throw std::runtime_error("timeLimit must be -1 or nonnegative");

        const Instance instance(values["map"].as<std::string>(),
            values["agents"].as<std::string>(), values["agentNum"].as<int>());
        const auto preprocess_start = run_output::Clock::now();
        const common::PreprocessResult preprocess = common::preprocess_instance(instance);
        const double preprocess_seconds = run_output::seconds_since(preprocess_start);
        const lacam_pc::StarResult result = lacam_pc::StarSolver(instance, options).solve(preprocess);
        const lacam_pc::Result& solution = result.solution;

        const run_output::Fields fields = {
            {"solver", "LaCAM*-PC"},
            {"success", run_output::text(solution.success)},
            {"failure_kind", lacam_pc::to_string(solution.failure_kind)},
            {"message", solution.message},
            {"num_agents", run_output::text(instance.getNumAgents())},
            {"num_events", run_output::text(preprocess.event_graph.num_events())},
            {"sum_of_loss", run_output::text(solution.sum_of_loss)},
            {"sum_of_costs", run_output::text(solution.sum_of_costs)},
            {"preprocess_runtime_seconds", run_output::text(preprocess_seconds)},
            {"search_runtime_seconds", run_output::text(solution.search_runtime_seconds)},
            {"optimal", run_output::text(result.optimal)},
            {"first_incumbent", run_output::text(result.stats.first_incumbent)},
            {"time_to_first_incumbent_seconds",
                run_output::text(result.stats.time_to_first_incumbent_seconds)},
            {"successors_generated", run_output::text(result.stats.successors_generated)},
            {"low_level_nodes_expanded", run_output::text(result.stats.low_level_nodes_expanded)},
            {"stn_total_seconds", run_output::text(result.stats.stn_total_seconds)}};
        if (values["screen"].as<bool>())
            run_output::print_fields(fields);
        if (values.count("output"))
            run_output::append_csv_row(values["output"].as<std::string>(), fields);
        if (values.count("incumbentHistory"))
            save_incumbent_history(values["incumbentHistory"].as<std::string>(),
                result.stats.incumbent_history);
        if (values.count("savePaths"))
        {
            run_output::save_solution(values["savePaths"].as<std::string>(),
                solution.paths, preprocess.event_graph.per_agent(solution.completion_time));
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "LaCAM*-PC error: " << error.what() << std::endl;
        return 1;
    }
}
