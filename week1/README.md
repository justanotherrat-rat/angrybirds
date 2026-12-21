# Week 1: end-to-end workflow and Monte Carlo runs

This folder contains a short integration check for the existing Python-to-ns-3
workflow and a reproducible launcher for larger Monte Carlo studies.

## End-to-end smoke check

From the repository root, run:

```sh
python3 week1/verify_workflow.py --ns3-root "$HOME/ns-3-dev"
```

The check runs `run_pipeline.py` once and `run_replications.py` for two
replications. It generates fresh placement exports, invokes the ns-3 program,
and validates the expected CSV/JSON outputs, replication seeds, and aggregate
summary. The default smoke scenario is intentionally small (two ships, one
five-minute placement snapshot, 60 simulated seconds). Output is written to a
temporary directory and removed on success. Supply `--work-dir PATH` to retain
the generated files under a new `workflow-smoke-*` directory for inspection.

The smoke check still requires the Python dependencies, a configured ns-3
checkout, and a working C++ build. It is an integration test, not a mock of the
simulation.

## Monte Carlo study

Run the configured study with:

```sh
bash week1/run_monte_carlo.sh
```

Defaults are 20 replications, base seed `41000`, five ships, optimized UAV
placement, and a 60-minute scenario. Replication `i` uses NumPy seed
`41000 + i` and ns-3 run `41000 + i`. Results and per-replication exports are
kept in `week1/results/monte-carlo/`.

The run can be adjusted without editing the launcher:

```sh
NS3_ROOT="$HOME/ns-3-dev" \
N_REPLICATIONS=30 \
BASE_SEED=9000 \
WORK_DIR="$PWD/sim-out/week1-mc" \
bash week1/run_monte_carlo.sh --placement-mode midpoint
```

Additional runner and ns-3 options can be supplied after the script name. See
`python3 run_replications.py --help` for runner options. The existing runner
writes `replication_results.csv`, `replication_ship_metrics.csv`, and
`replication_summary.csv`; ns-3 output files are written in the work
directory's `ns3/` subdirectory.

### High offered-load Monte Carlo

The replication runner forwards unrecognized options to ns-3, so you can use
the Delivery 4 high-load traffic and radio profile for every seeded run:

```sh
N_REPLICATIONS=20 \
WORK_DIR="$PWD/week1/results/high-load" \
bash week1/run_monte_carlo.sh \
  --rateAdapt=ideal \
  --rateOutageTarget=0.12 \
  --stdL=80211ac --widthL=40 --modeL=auto \
  --stdKu=80211ac --widthKu=160 --modeKu=VhtMcs7 \
  --rtscts=1 \
  --simTime=3600 \
  --dataPeriodMin=3 --dataBytes=10000000 \
  --dataPktSize=2200 --dataBurstRateMbps=40 \
  --telemetryBytes=2200 --telemetryBurstPkts=60 \
  --telemetryPktGapUs=3000 --telemetryOrder=interleave
```

This is the project's documented high offered-load/objective-load profile
(10 MB Ku bursts at 40 Mbps and L-band telemetry trains), not a continuously
backlogged saturation source. Inspect PDR, delay, throughput, and drops across
replications; higher offered load can expose congestion and does not guarantee
that every objective passes.
