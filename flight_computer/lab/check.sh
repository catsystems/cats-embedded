#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -euo pipefail
cd "$(dirname "$0")/.."
if [[ $# -gt 1 ]]; then echo "Usage: lab/check.sh [--build | production-git-revision]" >&2; exit 2; fi
for test in tests/*/run.sh lab/tests/*/run.sh; do
  echo "Running $test"
  "$test"
done
if [[ $# == 0 ]]; then exit 0; fi

# Separate clean projects prevent stale objects or headers from masking a dependency.
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
mkdir "$work/production" "$work/current"
cp -R src lib platformio.ini pre_config.py "$work/production/"
cp -R src lib lab platformio.ini pre_config.py "$work/current/"
pio run --project-dir "$work/production"
pio run --project-dir "$work/current" -e release -e trace -e replay -e replay-estimator

compare_release() {
  local artifact
  for artifact in firmware.bin firmware.elf; do
    local production="$work/production/.pio/build/release/$artifact"
    local reference="$1/.pio/build/release/$artifact"
    sha256sum "$production" "$reference"
    cmp "$production" "$reference"
    echo "Lab-free $artifact matches $2 byte for byte."
  done
}
compare_release "$work/current" "the full checkout"

if [[ $1 != --build ]]; then
  mkdir "$work/base"
  git -C .. archive "$1" flight_computer | tar -x -C "$work/base"
  pio run --project-dir "$work/base/flight_computer" -e release
  compare_release "$work/base/flight_computer" "$1"
fi
