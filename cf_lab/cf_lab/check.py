"""`./cf check`: fly every simulation profile; passing all clears the code for the arena."""

import argparse
import sys

from cf_lab import clearance, report
from cf_lab.flight import Abort, add_stack_arguments, Flight, INTERRUPTED, LAB, what_flies

PROFILES = ['ideal', 'arena', 'slow_link', 'heavy']


def main():
    parser = argparse.ArgumentParser(prog='cf check')
    add_stack_arguments(parser)
    args = parser.parse_args()
    args.target, args.gui = 'sim', False
    command = what_flies(args)

    results = []
    for profile in PROFILES:
        print(f'\n=== {profile} ===', flush=True)
        args.profile = profile
        try:
            results.append(Flight(args, profile).run())
        except Abort as abort:
            clearance.store(LAB, command, {'passed': False, 'flights': results})
            sys.exit(f'NOT CLEARED: {abort}')
        print(report.summary(results[-1]), flush=True)
        if results[-1]['outcome'] == INTERRUPTED:
            break

    passed = all(result['passed'] for result in results)
    clearance.store(LAB, command, {'passed': passed, 'flights': results})
    print('\n' + '=' * 60)
    for result in results:
        rmse = f'{result["rmse"] * 100:5.1f} cm' if 'rmse' in result else '    -   '
        print(f'{"PASS" if result["passed"] else "FAIL"}  {result["name"]:<10} RMSE {rmse}')
    print(f'\n{"CLEARED for the arena" if passed else "NOT CLEARED"}, '
          f'code {clearance.code_hash(LAB)}')
    sys.exit(0 if passed else 1)


if __name__ == '__main__':
    main()
