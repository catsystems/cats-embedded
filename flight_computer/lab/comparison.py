# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Compare observable behavior. A reproduced fault remains a finding."""
from itertools import zip_longest

import profiles


def compare(meta, native, board, crc32, exit_status=0):
    result = dict(status="incomplete", sha256=meta["sha256"], differences=[], findings=list(native["findings"]))
    if (exit_status or not board["intact"] or board["deviceCrc32"] != crc32
            or board["frames"] != meta["frames"] or not board["continuous"]):
        result["differences"].append("incomplete trace or input mismatch")
        return result
    if "phases" not in native:
        result["differences"].append("no native timeline for comparison")
        return result

    differences, findings = result["differences"], result["findings"]
    config = profiles.normalize(native.get("configuration", {}))
    expected = profiles.settings(config)
    if native.get("settings", profiles.settings({})) != expected:
        differences.append("native settings differ from the selected profile")
    if board["settings"] != expected:
        differences.append("board settings differ from the selected profile")
    # A host virtual millisecond is exact. Board timestamps include startup,
    # scheduling, real conversion time and interrupt latency. Report deltas.
    timelines = [("phases", "phaseMs"), ("queued", "queuedMs"), ("events", "workerMs"), ("outputs", "outputsMs")]
    if profiles.profile_id(config):
        timelines.extend([("servo1", "servo1Ms"), ("servo2", "servo2Ms")])
    for key, bench in timelines:
        reference, observed = native.get(key), board.get(bench)
        if reference is None or observed is None:
            differences.append(f"{key} timeline missing")
            continue
        if [v for _, v in reference] != [v for _, v in observed]:
            differences.append(f"{key} sequence differs")
        else:
            result[key + "_delta_ms"] = [b - a for (a, _), (b, _) in zip(reference, observed)]

    if any(a is None or b is None or a[1] != b[1] or a[0] > b[0]
           for a, b in zip_longest(board["queuedMs"], board["workerMs"])):
        findings.append("board event admission and worker execution disagree")
    else:
        result["worker_delay_ms"] = [b - a for (a, _), (b, _) in zip(board["queuedMs"], board["workerMs"])]
    if [v for _, v in board["workerMs"]] != [v for _, v in board["workerEndMs"]]:
        findings.append("event worker did not finish every action before capture ended")

    # Real health checks still run on an unloaded bench. Preserve every raw
    # error and compare sensor/filter bits separately from continuity and power.
    observed = previous = 0
    for ms, mask in board["errorsMs"]:
        # Before two complete conversion cycles the tasks can still observe
        # the reset frame. Ignore only transient sensor bits in this window.
        if ms > 20:
            observed |= previous | mask
        else:
            observed |= mask & ~0x6120
        previous = mask
    observed |= previous
    result["board_error_mask_seen"] = observed
    result["bench_continuity_and_power_mask"] = observed & 0x1a
    if (observed & ~0x1a) != native["errors_seen"]:
        differences.append("error masks differ after excluding battery and continuity flags")
    if board["queueFailures"] or board["recorderDrops"]:
        findings.append("event or recorder queue lost data")
    if board["txFailures"] or board["rxGaps"] or board["rxRepairAttempts"] != board["rxRestored"]:
        findings.append("UART transmission failure, RX gap or incomplete RX repair")
    timing = board["timing"]
    # Temperature packets arrive every 2 s even without a position fix. Allow
    # two intervals plus two 100 ms receiver polling periods before flagging.
    if (timing.get("maxRxSilenceUs") or 0) > 4_200_000:
        findings.append("no valid UART receive frame for over 4.2 s")
    # Telemetry starts after a 5 s boot delay and three 100 ms settings waits.
    # Check both edges, including the case where there is no second payload.
    if ((timing.get("firstPayloadDelayUs") or 0) > 6_000_000
            or (timing.get("maxPayloadGapUs") or 0) > 200_000
            or (timing.get("payloadTailUs") or 0) > 200_000
            or (meta["frames"] >= 600 and not timing["txPayloads"])):
        findings.append("10 Hz telemetry payload stream missing or interrupted")
    if timing["syncFailures"]:
        findings.append("periodic recorder sync failed")
    if board["syntheticStops"]:
        findings.append("input ended while the recorder was active")
    # A timer may deliver LIFTOFF before the corresponding FSM transition.
    launch = any(phase == 3 for _, phase in board["phaseMs"]) or any(event == 2 for _, event in board["workerMs"])
    recording = int(launch and config["ev_liftoff"][:2] == [7, 2])
    if any(board[key] != recording for key in ("openAttempts", "opened", "healthyFileCloses", "closeSpansEnded")):
        findings.append("recorder open or close count differs from the configured flight actions")
    if (board["removedMasks"] != [15] * recording
            or sorted(index for index, _ in board["scratchFiles"]) != list(range(recording * 4))
            or any(size in (0, 0xffffffff) for _, size in board["scratchFiles"])):
        findings.append("recorder scratch files incomplete or cleanup not confirmed")
    result["status"] = "diverged" if differences else "matched"
    return result
