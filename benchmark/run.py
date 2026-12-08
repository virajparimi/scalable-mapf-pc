"""Run one planner on benchmark instances and write one CSV row per instance.

Example:
    python3 benchmark/run.py --planner lacam_pc --suite cross_map --output results/lacam_pc_cross_map.csv
"""
import argparse
import csv
import os
import subprocess
import sys
import tempfile

BENCHMARK = os.path.dirname(os.path.abspath(__file__))
PLANNERS = ('pibt_pc', 'lacam_pc', 'lacam_star_pc', 'cbs_pc', 'pbs_pc')
SUITES = ('sweeps', 'cross_map', 'precedence_structure', 'large_scale')
DEFAULT_TIME_LIMIT = {'sweeps': 30, 'cross_map': 30, 'precedence_structure': 30, 'large_scale': 300}
SOLVER_NAMES = {'pibt_pc': 'PIBT-PC', 'lacam_pc': 'LaCAM-PC', 'lacam_star_pc': 'LaCAM*-PC',
                'cbs_pc': 'CBS-PC', 'pbs_pc': 'PBS-PC'}
# The columns each planner writes, used for the row of a run that ends without a result
RESULT_FIELDS = ['solver', 'success', 'failure_kind', 'message', 'num_agents', 'num_events', 'sum_of_loss',
                 'sum_of_costs', 'preprocess_runtime_seconds', 'search_runtime_seconds']
STAR_FIELDS = ['optimal', 'first_incumbent', 'time_to_first_incumbent_seconds', 'successors_generated',
               'low_level_nodes_expanded', 'stn_total_seconds']


def failed_row(args, message):
    fields = RESULT_FIELDS + (STAR_FIELDS if args.planner == 'lacam_star_pc' else [])
    row = dict.fromkeys(fields, '')
    row.update(solver=SOLVER_NAMES[args.planner], success='false', failure_kind='PlannerError', message=message)
    return row


def planner_command(args, row, output):
    binary = os.path.join(args.bin, args.planner)
    command = [binary, '-m', os.path.join(BENCHMARK, row['map']),
               '-a', os.path.join(BENCHMARK, row['instance']),
               '-k', row['num_agents'], '-o', output, '-s', '0']
    time_limit = args.time_limit or DEFAULT_TIME_LIMIT[row['suite']]
    command += ['-t', str(time_limit), '--seed', str(args.seed)]
    if args.save_paths:
        name = os.path.basename(row['instance']).replace('.agents', '.paths')
        command += ['--savePaths', os.path.join(args.save_paths, name)]
    return command + args.planner_args


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--planner', required=True, choices=PLANNERS)
    parser.add_argument('--suite', required=True, choices=SUITES)
    parser.add_argument('--output', required=True, help='CSV file to append results to')
    parser.add_argument('--bin', default='build/bin', help='folder with the planner programs')
    parser.add_argument('--time-limit', type=float, help='search time limit in seconds (default: as in the paper)')
    parser.add_argument('--seed', type=int, default=1, help='random seed for every planner')
    parser.add_argument('--limit', type=int, help='run only the first N instances of the suite')
    parser.add_argument('--save-paths', help='folder to write each solution to')
    parser.add_argument('planner_args', nargs='*', help='extra planner options, after --')
    args = parser.parse_args()

    with open(os.path.join(BENCHMARK, 'index.csv')) as index:
        rows = [row for row in csv.DictReader(index) if row['suite'] == args.suite]
    rows = rows[:args.limit] if args.limit else rows
    if args.save_paths:
        os.makedirs(args.save_paths, exist_ok=True)
    if os.path.dirname(args.output):
        os.makedirs(os.path.dirname(args.output), exist_ok=True)

    for number, row in enumerate(rows, 1):
        with tempfile.TemporaryDirectory() as scratch:
            result_file = os.path.join(scratch, 'result.csv')
            # A planner that crashes or is killed (for example for lack of memory) is recorded as a failed run
            code = subprocess.run(planner_command(args, row, result_file), stdout=subprocess.DEVNULL).returncode
            if code == 0 and os.path.exists(result_file):
                with open(result_file) as result:
                    result_row = next(csv.DictReader(result))
            else:
                result_row = failed_row(args, 'planner exited with code %d' % code)
        result_row = {'instance': row['instance'], 'suite': row['suite'], **result_row}
        new_file = not os.path.exists(args.output) or os.path.getsize(args.output) == 0
        with open(args.output, 'a', newline='') as output:
            writer = csv.DictWriter(output, fieldnames=list(result_row.keys()), lineterminator='\n')
            if new_file:
                writer.writeheader()
            writer.writerow(result_row)
        print('%d/%d %s %s %s' % (number, len(rows), row['instance'], result_row['failure_kind'],
                                  result_row['sum_of_loss']), file=sys.stderr)


if __name__ == '__main__':
    main()
