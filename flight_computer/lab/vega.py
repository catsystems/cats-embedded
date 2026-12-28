#!/usr/bin/env python3
# Copyright (C) 2026 Control and Telemetry Systems GmbH
# SPDX-License-Identifier: GPL-3.0-or-later
"""Run the Vega flight tasks. Only 'bench' opens hardware. No command flashes a board."""
import argparse
from collections import Counter
import concurrent.futures
import json
import multiprocessing
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import zlib

from cases import archive, describe, load_case, save, store_input
import profiles
import simulator
from scenarios import assess, digest, recorded

LAB = Path(__file__).resolve().parent
TOOLS = Path(os.environ.get("CATS_TOOLS", LAB.parents[2] / "cats-tools")).resolve()


def run_case(binary, data, meta, out=None, *, configuration=None):
    args = [binary]
    if out:
        args += ["--trace", out / "samples.csv", "--marks", out / "marks.csv"]
    result = json.loads(subprocess.check_output(args, input=data, timeout=45))
    if configuration is not None or "settings" in result:
        config = profiles.normalize({} if configuration is None else configuration)
        custom = config != profiles.normalize({})
        if result.get("settings") != (profiles.settings(config) if custom else None):
            raise ValueError("selected profile does not match the native executable")
        if custom:
            result["configuration"] = config
    result["input_sha256"] = meta["sha256"]
    result["findings"] = assess(result, meta)
    if result["frames"] != meta["frames"]:
        raise ValueError("native runner did not consume all inputs")
    return result


def seed_case(args):
    binary, seed, configuration, simulation = args
    data, meta = simulator.generate(seed, simulation)
    meta = describe(data, meta)
    try:
        result = run_case(binary, data, meta, configuration=configuration)
    except (subprocess.SubprocessError, ValueError) as exc:
        result = dict(input_sha256=meta["sha256"], findings=[f"runner failure: {exc}"], worker_delay_ms=[])
    return data, meta, result


def sweep(binary, args, progress=None, cancelled=None, *, configuration=None):
    simulation = simulator.options_for(getattr(args, "simulation", None) or {"mode": "classic"})
    findings = Counter()
    delayed = 0
    worst = (0, None)
    flagged = []
    (args.out / "inputs").mkdir()
    pool = concurrent.futures.ProcessPoolExecutor(args.jobs, mp_context=multiprocessing.get_context("spawn"))
    completed = 0
    with (args.out / "cases.jsonl").open("x") as rows, pool:
        # Bound retained raw inputs on Python versions without map(buffersize=...).
        stop = args.seed + args.count
        batch = args.jobs * (1 if simulation.get("altitude") in ("mid", "high") else 4)
        for start in range(args.seed, stop, batch):
            if cancelled and cancelled():
                break
            seeds = range(start, min(start + batch, stop))
            for data, meta, result in pool.map(seed_case, ((binary, seed, configuration, simulation) for seed in seeds)):
                archive(args.out, rows, data, meta, result)
                completed += 1
                findings.update(result["findings"])
                if result["findings"]:
                    flagged.append(meta["seed"])
                lag = max(result["worker_delay_ms"], default=0)
                delayed += lag > 0
                if lag > worst[0]:
                    worst = lag, meta["seed"]
            if progress:
                progress(completed, len(flagged), delayed)
    summary = dict(simulation=simulation, total=completed, first_seed=args.seed, flagged=len(flagged), flagged_seeds=flagged,
                   findings=findings, delayed_worker_cases=delayed, worst_worker_ms=worst[0], worst_seed=worst[1])
    if completed != args.count:
        summary.update(cancelled=True, requested=args.count)
    save(args.out / "summary.json", summary)
    print(json.dumps(summary))
    return int(bool(flagged))


def decode(path, gaps, align_jitter):
    source = path.read_bytes()
    if path.suffix.lower() == ".json":
        log = json.loads(source)
    elif path.suffix.lower() == ".cfl":
        if align_jitter:
            raise ValueError("--align-jitter is for Estimator Lab simulator JSON only")
        manifest = TOOLS / "cats-estimator-lab/src-tauri/Cargo.toml"
        log = json.loads(subprocess.check_output([
            "cargo", "run", "--quiet", "--locked", "--manifest-path", manifest,
            "--example", "reconstruct", "--", path.resolve(), "--decode-only"]))
        if path.read_bytes() != source:
            raise ValueError("source changed while decoding")
    else:
        raise ValueError("expected a .cfl or Estimator Lab .json file")
    data, meta = recorded(log, gaps, align_jitter)
    meta.update(file=path.name, source_sha256=digest(source))
    return data, meta


def observatory(driver, output, **options):
    manifest = TOOLS / "cats-observatory/src-tauri/Cargo.toml"
    if output.exists():
        raise ValueError("choose a new output directory")
    output.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, CATS_ESTIMATOR_BENCH_OUTPUT=str(output.resolve()), **options)
    proc = subprocess.run(["cargo", "test", "--locked", "--manifest-path", manifest, "--lib",
                           "probe_source::vega_replay::" + driver, "--", "--exact", "--ignored", "--nocapture"], env=env)
    if not (output / "summary.json").is_file():
        raise ValueError("no session summary, check the driver output and cats-tools version")
    return proc.returncode


def bench(args):
    from comparison import compare
    if args.command == "verify":
        data, meta, native, _ = load_case(args.case)
        session = args.case
        status = observatory("inspect_recording", args.out, CATS_VEGA_SESSION=str(session.resolve()))
    else:
        if not args.inert_bench:
            raise ValueError("bench requires --inert-bench after disconnecting loads and preparing the replay firmware")
        if not args.elf.is_file():
            raise ValueError("bench requires an existing replay ELF")
        data, meta, native, runner = load_case(args.case, args.seed)
        session = args.out
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp).resolve() / "input.bin"
            path.write_bytes(data)
            status = observatory("connected_replay", args.out, CATS_VEGA_REPLAY=str(path), CATS_VEGA_INERT="1",
                                 CATS_VEGA_CRC32=str(zlib.crc32(data)),
                                 CATS_ESTIMATOR_BENCH_ELF=str(args.elf.resolve()))
        store_input(args.out, data, meta, runner)
        save(args.out / "native.json", native)
    provenance = json.loads((session / "provenance.json").read_bytes())
    summary = json.loads((args.out / "summary.json").read_bytes())
    if provenance["frames"] != meta["frames"] or provenance["inputCrc32"] != zlib.crc32(data):
        raise ValueError("captured input identity mismatch")
    report = compare(meta, native, summary, zlib.crc32(data), status)
    save(args.out / "comparison.json", report)
    print(json.dumps(report))
    print(session / "replay.catstrace")
    if report["status"] == "incomplete":
        return 2
    return int(bool(report["findings"] or report["differences"]))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="command", required=True)
    for name, description in [
        ("generate", "simulate one vertical flight and run the native tasks"),
        ("import", "replay a previous .cfl or Estimator Lab JSON file"),
        ("sweep", "run and archive a range of flight seeds"),
        ("select", "export an archived seed without regenerating it"),
        ("run", "rerun an exact case through today's native code with CSV traces"),
        ("bench", "stream an exact case to an unloaded replay board over SWD"),
        ("verify", "recheck a saved hardware session offline with Observatory"),
    ]:
        parser = sub.add_parser(name, help=description)
        parser.add_argument("--out", type=Path, required=True, help="new output directory")
        if name in ("generate", "sweep"):
            parser.add_argument("--seed", type=int, default=0)
            parser.add_argument("--mode", choices=("classic", "realistic", "stress"), default="classic")
            parser.add_argument("--altitude", choices=("typical", "mid", "high"), default="typical")
            parser.add_argument("--motor", default="auto", choices=["auto", *(m["id"] for m in simulator.MOTORS)])
            parser.add_argument("--fault", choices=["auto", *simulator.FAULTS], default="auto")
            parser.add_argument("--severity", choices=simulator.SEVERITY, default="moderate")
        if name == "sweep":
            parser.add_argument("--count", type=int, default=1000)
            parser.add_argument("--jobs", type=int, default=min(8, os.cpu_count() or 1))
        if name == "import":
            parser.add_argument("input", type=Path)
            parser.add_argument("--allow-gaps", action="store_true", help="feed missing observations as invalid")
            parser.add_argument("--align-jitter", action="store_true",
                                help="align Estimator Lab JSON to its 0/5 ms grid within ±2 ms")
        if name in ("select", "run", "bench"):
            parser.add_argument("case", type=Path, help="case directory or sweep directory with --seed")
            parser.add_argument("--seed", type=int, required=name == "select")
        if name == "verify":
            parser.add_argument("case", type=Path, help="directory produced by bench")
        if name == "bench":
            parser.add_argument("--elf", type=Path, default=LAB.parent / ".pio/build/replay/firmware.elf")
            parser.add_argument("--inert-bench", action="store_true",
                                help="confirm physical isolation and replay firmware, writes temporary files on Vega")
    args = cli.parse_args()
    if args.command in ("bench", "verify"):
        return bench(args)
    if args.command == "sweep" and min(args.jobs, args.count) <= 0:
        cli.error("count and jobs must be positive")
    if args.command in ("sweep", "generate") and args.seed < 0:
        cli.error("seed must be nonnegative")
    if args.command in ("generate", "sweep"):
        try:
            args.simulation = simulator.options_for({k: getattr(args, k) for k in
                                                    ("mode", "altitude", "motor", "fault", "severity")})
        except ValueError as exc:
            cli.error(str(exc))
    if args.command in ("select", "run"):
        data, meta, native, runner = load_case(args.case, args.seed)
        if args.command == "select":
            args.out.mkdir(parents=True)
            store_input(args.out, data, meta, runner)
            save(args.out / "native.json", native)
            print(json.dumps(dict(seed=meta["seed"], sha256=meta["sha256"], findings=native["findings"])))
            return 0
    elif args.command != "sweep":
        data, meta = (simulator.generate(args.seed, args.simulation) if args.command == "generate"
                      else decode(args.input, args.allow_gaps, args.align_jitter))
        meta = describe(data, meta)
    with tempfile.TemporaryDirectory() as tmp:
        binary = Path(tmp) / "vega-native"
        subprocess.run([LAB / "native/build.sh", binary], check=True)
        args.out.mkdir(parents=True)
        runner = dict(native_sha256=digest(binary.read_bytes()), model_sha256=simulator.model_hash(),
                      runtime=sys.version, clock="virtual-ms", configuration="firmware-defaults")
        if args.command == "sweep":
            save(args.out / "runner.json", runner)
            return sweep(binary, args)
        store_input(args.out, data, meta, runner)
        result = run_case(binary, data, meta, args.out)
        save(args.out / "native.json", result)
        print(json.dumps(result))
        return int(bool(result["findings"]))


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, EOFError, ValueError, KeyError, subprocess.SubprocessError) as error:
        print(f"vega: {error}", file=sys.stderr)
        sys.exit(2)
