"""Summarise navigation trials: python3 summarize_navigation.py DIRECTORY."""

import json
import math
from pathlib import Path
import statistics
import sys


def wilson_interval(successes, total, z=1.96):
    """Return the 95% confidence interval of a proportion (Wilson score)."""
    share = successes / total
    centre = share + z * z / (2 * total)
    spread = z * math.sqrt(share * (1 - share) / total + z * z / (4 * total * total))
    scale = 1 + z * z / total
    return (centre - spread) / scale, (centre + spread) / scale


def main():
    runs = [
        json.loads(path.read_text(encoding='utf-8'))
        for path in sorted(Path(sys.argv[1]).glob('seed_*.json'))]
    if not runs:
        sys.exit(f'no results in {sys.argv[1]}')
    trips = [trip for run in runs for trip in run['trips']]
    reached = [trip for trip in trips if trip['outcome'] == 'reached']
    low, high = wilson_interval(len(reached), len(trips))
    print(f"seeds: {', '.join(str(run['seed']) for run in runs)}")
    print(f'goals reached: {len(reached)} of {len(trips)} '
          f'(95% confidence interval {low:.1%} to {high:.1%})')
    for key in ('collisions', 'near_misses'):
        print(f"{key.replace('_', ' ')}: {sum(run[key] for run in runs)}")
    print(f"distance driven: {sum(trip['distance'] for trip in trips):.0f} m")
    speeds = [trip['distance'] / trip['duration'] for trip in reached]
    for label, values, unit in (
        ('trip duration', [trip['duration'] for trip in reached], 's'),
        ('average speed', speeds, 'm/s'),
        ('true distance from goal', [trip['position_error'] for trip in reached], 'm'),
        ('localisation error at goal',
         [trip['localisation_error'] for trip in reached], 'm'),
    ):
        print(f'{label}: mean {statistics.mean(values):.3f}, sd {statistics.stdev(values):.3f}, '
              f'median {statistics.median(values):.3f}, max {max(values):.3f} {unit}')


if __name__ == '__main__':
    main()
