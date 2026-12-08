"""Summarize result CSVs written by run.py, per suite and planner.

Example:
    python3 benchmark/summarize.py results/*.csv
"""
import argparse
import csv
import os
import statistics
from collections import defaultdict

BENCHMARK = os.path.dirname(os.path.abspath(__file__))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('results', nargs='+', help='CSV files written by run.py')
    args = parser.parse_args()

    with open(os.path.join(BENCHMARK, 'index.csv')) as index:
        loss_lb = {row['instance']: int(row['loss_lb']) for row in csv.DictReader(index)}
    groups = defaultdict(list)
    for path in args.results:
        with open(path) as results:
            for row in csv.DictReader(results):
                groups[(row['suite'], row['solver'])].append(row)

    header = ('suite', 'planner', 'runs', 'solved', 'success %', 'median first s', 'median loss / loss_lb')
    print('%-21s %-10s %6s %7s %10s %16s %22s' % header)
    for (suite, solver), rows in sorted(groups.items()):
        solved = [row for row in rows if row['success'] == 'true']
        # LaCAM*-PC searches until the time limit, so its time to a solution is the time to its first one
        times = [float(row.get('time_to_first_incumbent_seconds') or row['search_runtime_seconds']) for row in solved]
        ratios = [int(row['sum_of_loss']) / loss_lb[row['instance']] for row in solved]
        print('%-21s %-10s %6d %7d %10.1f %16s %22s' % (
            suite, solver, len(rows), len(solved), 100.0 * len(solved) / len(rows),
            '%.3f' % statistics.median(times) if times else '-',
            '%.3f' % statistics.median(ratios) if ratios else '-'))


if __name__ == '__main__':
    main()
