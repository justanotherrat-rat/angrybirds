#!/usr/bin/env python3
"""
T9 scale test: a 30-ship scenario (staggered bursts) runs to completion and yields the Ku verdict
(sum of per-ship mean burst throughput > 1000 Mbps) and the L-band verdict (> 5 Mbps per ship).

  python3 tests/run_scale_test.py --ns3-root ~/ns-3-dev [--sim-time 180] [--ships 30]

Slow by design: on the 1-core development sandbox 180 simulated seconds took about 17 minutes of wall clock.
The scenario is synthetic (tools/make_synthetic_scenario.py: every pair within 45 km has an L link, every ship has a
Ku link to the UAV), so the L-band numbers describe a fully meshed channel, not your real topology.
"""
import argparse, csv, subprocess, sys, tempfile
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--ns3-root", required=True)
ap.add_argument("--ships", type=int, default=30)
ap.add_argument("--sim-time", type=int, default=180)
args = ap.parse_args()
ROOT = Path(args.ns3_root).expanduser().resolve()
HERE = Path(__file__).resolve().parent
TMP = Path(tempfile.mkdtemp(prefix="uavmesh_t9_"))

subprocess.run([sys.executable, str(HERE.parent / "tools" / "make_synthetic_scenario.py"), str(TMP / "scenario"), str(args.ships), "3"], check=True)
out = TMP / "t9"
cmd = (f"uav_mesh_eval_main --dir={TMP / 'scenario'} --out={out} --stdL=80211ac --widthL=40 --modeL=auto --rateAdapt=ideal "
       "--rateOutageTarget=0.12 --stdKu=80211ac --widthKu=160 --modeKu=VhtMcs7 --rtscts=1 --dataBurstRateMbps=40 --dataBytes=10000000 "
       "--dataPktSize=2200 --dataPeriodMin=1 --warmup=20 --telemetryBytes=2200 --telemetryBurstPkts=10 --telemetryPktGapUs=3000 "
       f"--simTime={args.sim_time} --assertRoutes=0")
print(f"running {args.ships} ships for {args.sim_time} simulated seconds (this takes a while) ...")
p = subprocess.run(["./ns3", "run", cmd, "--no-build"], cwd=ROOT, capture_output=True, text=True)
if p.returncode:
    print((p.stdout + p.stderr)[-3000:])
    sys.exit("the program did not complete")
for l in p.stdout.splitlines():
    if l.startswith(("[capacity]", "[traffic]", "Telemetry PDR", "Telemetry mean e2e", "Data-transfer PDR", "In flight", "Loss accounting")):
        print(l[:240])
dt = list(csv.DictReader(open(str(out) + "_datatransfer.csv")))
lt = list(csv.DictReader(open(str(out) + "_lthroughput.csv")))
ku = [float(r["throughput_kbps"]) for r in dt]
l = [float(r["throughput_kbps"]) for r in lt]
ku_sum = sum(ku) / 1000
print(f"\nKu verdict: sum of per-ship mean burst throughput {ku_sum:.1f} Mbps (> 1000 needed for 30 ships): {'PASS' if ku_sum > 1000 * args.ships / 30 else 'FAIL'}; "
      f"ships above 33.33 Mbps: {sum(k > 33330 for k in ku)}/{args.ships}")
print(f"L verdict : per-ship mean burst throughput min {min(l)/1000:.2f} / max {max(l)/1000:.2f} Mbps; ships above 5 Mbps: {sum(k > 5000 for k in l)}/{args.ships}: "
      f"{'PASS' if all(k > 5000 for k in l) else 'FAIL'}")
dr = list(csv.DictReader(open(str(out) + "_drops.csv")))
print("loss accounting within 0.1% for every flow: " + ("yes" if all(r["accounting_ok"] == "1" for r in dr) else "NO (see _drops.csv 'unaccounted' and the 'In flight' line)"))
print(f"outputs in {TMP}")
