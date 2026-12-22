#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
export CARE_DARK_ROOM=1
exec bash tools/record_experiment.sh "$@"
