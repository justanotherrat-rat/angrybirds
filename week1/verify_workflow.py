#!/usr/bin/env python3
"""Run and verify the pipeline and replication CLIs against a real ns-3 checkout."""

import argparse
import csv
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]
PIPELINE = REPO_ROOT / "run_pipeline.py"
REPLICATIONS = REPO_ROOT / "run_replications.py"
REPO_VENV_PYTHON = REPO_ROOT / ".vesselenv" / ("Scripts/python.exe" if os.name == "nt"
                                                else "bin/python")
PYTHON_COMMAND = os.environ.get(
    "PYTHON", str(REPO_VENV_PYTHON) if REPO_VENV_PYTHON.is_file() else sys.executable)


def read_csv(path: Path, required_columns: set[str]) -> list[dict[str, str]]:
    if not path.is_file() or path.stat().st_size == 0:
        raise RuntimeError(f"expected a non-empty CSV at {path}")
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        columns = set(reader.fieldnames or ())
        missing = required_columns - columns
        if missing:
            raise RuntimeError(f"{path} is missing columns: {', '.join(sorted(missing))}")
        rows = list(reader)
    if not rows:
        raise RuntimeError(f"expected at least one data row in {path}")
    return rows


def check_ns3_run(ns3_dir: Path, prefix: str, expected_run: int) -> None:
    read_csv(ns3_dir / f"{prefix}_telemetry.csv", {"ship", "rx_receptions", "pdr"})
    read_csv(ns3_dir / f"{prefix}_datatransfer.csv",
             {"ship", "offered_pkts", "rx_pkts", "throughput_kbps"})
    read_csv(ns3_dir / f"{prefix}_linkbudget.csv",
             {"step", "i", "j", "band", "rx_dbm", "outage_prob"})
    read_csv(ns3_dir / f"{prefix}_mac.csv",
             {"band", "failed_attempts", "frames_dropped_after_retries"})
    meta_path = ns3_dir / f"{prefix}_meta.json"
    if not meta_path.is_file():
        raise RuntimeError(f"expected ns-3 metadata at {meta_path}")
    with meta_path.open() as stream:
        metadata = json.load(stream)
    if metadata.get("rng_run") != expected_run:
        raise RuntimeError(
            f"{meta_path} records rng_run={metadata.get('rng_run')!r}, "
            f"expected {expected_run}")


def check_export(export_dir: Path) -> None:
    read_csv(export_dir / "nodes.csv", {"step", "t_s", "node", "x", "y", "z"})
    read_csv(export_dir / "links.csv", {"step", "t_s", "i", "j", "band", "dist_m"})


def run_command(command: list[str]) -> None:
    print("\n[week1] running:", " ".join(command), flush=True)
    subprocess.run(command, cwd=REPO_ROOT, check=True)


def verify(ns3_root: Path, work_dir: Path, args: argparse.Namespace) -> None:
    ns3_root = ns3_root.expanduser().resolve()
    if not (ns3_root / "ns3").is_file():
        raise FileNotFoundError(f"{ns3_root}/ns3 does not exist")

    shared_sim_args = [
        "--simTime=60",
        "--warmup=5",
        "--telemetryPeriodS=5",
        "--dataPeriodMin=0.05",
        "--dataBytes=1024",
        "--dataPktSize=512",
        "--dataPktGapMs=1",
    ]
    scenario_args = [
        "--sim-time", str(args.placement_minutes),
        "--calc-interval", str(args.calc_interval_minutes),
        "--n-ships", str(args.n_ships),
    ]

    pipeline_dir = work_dir / "pipeline"
    pipeline_export = pipeline_dir / "export"
    pipeline_prefix = pipeline_dir / "ns3" / "pipeline"
    run_command([
        PYTHON_COMMAND, str(PIPELINE),
        "--ns3-root", str(ns3_root),
        "--export-dir", str(pipeline_export),
        "--plot-dir", str(pipeline_dir / "plots"),
        "--out", str(pipeline_prefix),
        "--placement-budget-s", str(args.placement_budget_s),
        *scenario_args,
        *shared_sim_args,
    ])
    check_export(pipeline_export)
    check_ns3_run(pipeline_prefix.parent, pipeline_prefix.name, expected_run=1)

    replication_dir = work_dir / "replications"
    run_command([
        PYTHON_COMMAND, str(REPLICATIONS),
        "--ns3-root", str(ns3_root),
        "--work-dir", str(replication_dir),
        "--out-prefix", "smoke",
        "--n", str(args.replications),
        "--seed", str(args.seed),
        "--placement-mode", "midpoint",
        *scenario_args,
        *shared_sim_args,
    ])

    results = read_csv(replication_dir / "replication_results.csv",
                       {"replication", "seed", "placement", "data_pdr_pct"})
    if len(results) != args.replications:
        raise RuntimeError(
            f"expected {args.replications} replication rows, found {len(results)}")
    for index, row in enumerate(results):
        if int(row["replication"]) != index or int(row["seed"]) != args.seed + index:
            raise RuntimeError(f"unexpected replication index/seed row: {row}")
        export_dir = replication_dir / "exports" / f"rep{index}"
        check_export(export_dir)
        check_ns3_run(replication_dir / "ns3", f"smoke{index}", args.seed + index)

    read_csv(replication_dir / "replication_ship_metrics.csv",
             {"replication", "ship", "pdr_pct", "all_criteria_pass"})
    read_csv(replication_dir / "replication_summary.csv",
             {"metric", "n", "mean", "std", "min", "max"})
    print(f"\n[week1] PASS: pipeline and {args.replications} seeded replications verified.")
    print(f"[week1] outputs: {work_dir}")


def positive_int(value: str) -> int:
    number = int(value)
    if number < 1:
        raise argparse.ArgumentTypeError("must be at least 1")
    return number


def positive_float(value: str) -> float:
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("must be greater than 0")
    return number


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    default_ns3 = os.environ.get("NS3_ROOT", "~/ns-3-dev")
    parser.add_argument("--ns3-root", default=default_ns3)
    parser.add_argument("--work-dir", type=Path,
                        help="retain outputs under a new workflow-smoke-* directory here")
    parser.add_argument("--replications", type=positive_int, default=2)
    parser.add_argument("--seed", type=int, default=41000)
    parser.add_argument("--n-ships", type=positive_int, default=2)
    parser.add_argument("--placement-minutes", type=positive_float, default=5.0)
    parser.add_argument("--calc-interval-minutes", type=positive_float, default=5.0)
    parser.add_argument("--placement-budget-s", type=positive_float, default=2.0)
    args = parser.parse_args()
    if args.n_ships < 2:
        parser.error("--n-ships must be at least 2")
    if args.seed < 1:
        parser.error("--seed must be at least 1 for ns-3 RNG runs")

    if args.work_dir is None:
        with tempfile.TemporaryDirectory(prefix="week1-workflow-") as temp_dir:
            verify(Path(args.ns3_root), Path(temp_dir), args)
    else:
        args.work_dir = args.work_dir.expanduser().resolve()
        args.work_dir.mkdir(parents=True, exist_ok=True)
        work_dir = Path(tempfile.mkdtemp(prefix="workflow-smoke-", dir=args.work_dir))
        verify(Path(args.ns3_root), work_dir, args)


if __name__ == "__main__":
    main()
