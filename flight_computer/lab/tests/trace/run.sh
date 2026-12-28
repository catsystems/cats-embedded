#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
flags=(-Wall -Wextra -Werror -fsanitize=undefined -fno-sanitize-recover=all -I. -I../../../src)
trace=(-I../.. -DCATS_TRACE -DCATS_TRACE_BUILD_ID=0x12345678u)
"${CC:-cc}" -std=c17 "${flags[@]}" "${trace[@]}" -c linkage.c -o "$work/caller.o"
"${CXX:-c++}" -std=c++20 "${flags[@]}" "${trace[@]}" ../../trace.cpp test.cpp "$work/caller.o" -o "$work/trace"
"$work/trace"
"${CC:-cc}" -std=c17 "${flags[@]}" linkage.c -o "$work/disabled"
"$work/disabled"
echo "Trace C linkage, publication, ticket wrap, task descriptors, interrupt masking, freeze and disabled hooks passed."
