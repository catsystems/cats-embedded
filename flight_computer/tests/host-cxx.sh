#!/usr/bin/env bash
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
set -eu

flags=(-std=c++20 -Wall -Wextra -Werror)
if [[ ${CI:-} == true ]]; then
  flags+=(-O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all)
fi

exec "${CXX:-c++}" "${flags[@]}" "$@"
