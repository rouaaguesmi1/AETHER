#!/usr/bin/env bash
# Run the station tour once per seed and keep the raw results.
#
# Usage, inside the built environment:
#   navigation_trials.sh OUTPUT_DIRECTORY GOALS_PER_ROBOT SEED...
set -euo pipefail

if (( $# < 3 )); then
  sed -n '2,5p' "$0" | sed 's/^# \{0,1\}//' >&2
  exit 2
fi
output="$(realpath -m "$1")"
goals="$2"
shift 2
mkdir -p "$output"

for seed in "$@"; do
  result="$output/seed_${seed}.json"
  rm -f "$result"
  echo "seed $seed"
  # The launch's own exit code is not used: Nav2 may crash while closing, after
  # the results have been written.
  ros2 launch aether_bringup navigation.launch.py \
    gui:=false rviz:=false exit_after_tour:=true \
    seed:="$seed" goals_per_robot:="$goals" output:="$result" \
    >"$output/seed_${seed}.log" 2>&1 || true
  if [[ ! -f "$result" ]]; then
    echo "no result for seed $seed; see $output/seed_${seed}.log" >&2
    exit 1
  fi
done
