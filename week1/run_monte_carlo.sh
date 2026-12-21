#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "$0")/.." && pwd)"
ns3_root="${NS3_ROOT:-$HOME/ns-3-dev}"
replications="${N_REPLICATIONS:-20}"
base_seed="${BASE_SEED:-41000}"
work_dir="${WORK_DIR:-$repo_root/week1/results/monte-carlo}"
if [[ -n "${PYTHON:-}" ]]; then
  python_cmd="$PYTHON"
elif [[ -x "$repo_root/.vesselenv/bin/python" ]]; then
  python_cmd="$repo_root/.vesselenv/bin/python"
else
  python_cmd="python3"
fi

exec "$python_cmd" "$repo_root/run_replications.py" \
  --ns3-root "$ns3_root" \
  --work-dir "$work_dir" \
  --out-prefix mc \
  --n "$replications" \
  --seed "$base_seed" \
  "$@"
