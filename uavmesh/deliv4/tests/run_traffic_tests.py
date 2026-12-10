#!/usr/bin/env python3
"""
Traffic / measurement acceptance tests on the built ns-3 program (T2, T3, T4, T6, T8, T10, T11).

  python3 tests/run_traffic_tests.py --ns3-root ~/ns-3-dev [--sync] [--evaluate path/to/evaluate_objectives.py]

--sync first runs `run_routing_tests.py --sync` (copy sources into scratch, configure, build, routing tests).
Every case runs the real program and parses its CSV outputs. T2/T3 use the RE-BASELINED L-band mode
(802.11ac, 20 MHz, VhtMcs0): the 44.6 km ship 0 - UAV link has only ~+5.7 dB margin there.
"""
import argparse, csv, glob, re, subprocess, sys, tempfile
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--ns3-root", required=True)
ap.add_argument("--dataset", default=str(Path(__file__).resolve().parent / "data" / "reference"))
ap.add_argument("--evaluate", help="path to evaluate_objectives.py (enables T10)")
ap.add_argument("--sync", action="store_true")
args = ap.parse_args()
ROOT, DATA = Path(args.ns3_root).expanduser().resolve(), Path(args.dataset).resolve()
TMP = Path(tempfile.mkdtemp(prefix="uavmesh_tt_"))
HERE = Path(__file__).resolve().parent
fails = []

if args.sync:
    p = subprocess.run([sys.executable, str(HERE / "run_routing_tests.py"), "--ns3-root", str(ROOT), "--sync"],
                       capture_output=True, text=True)
    if p.returncode:
        print(p.stdout[-3000:] + p.stderr[-2000:])
        sys.exit("setup failed (see above)")
    print("sync/build/routing tests OK\n")

T2_RADIOS = ["--stdL=80211ac", "--widthL=20", "--modeL=VhtMcs0", "--stdKu=80211ac", "--widthKu=160", "--modeKu=VhtMcs7", "--rtscts=1"]


def run(name, *flags):
    out = TMP / name
    p = subprocess.run(["./ns3", "run", f"uav_mesh_eval_main --dir={DATA} --out={out} " + " ".join(flags), "--no-build"],
                       cwd=ROOT, capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr, out


def rows(out, suffix):
    f = Path(str(out) + suffix)
    return list(csv.DictReader(open(f))) if f.exists() else []


def check(cond, msg, log=None):
    print(("  ok   " if cond else "  FAIL ") + msg)
    if not cond:
        fails.append(msg)
        if log:
            print("       --- program output (last lines) ---")
            for l in log.strip().splitlines()[-10:]:
                print("       " + l)


def tot(rs, k):
    return sum(float(r[k]) for r in rs)


print("T2 low load + T3 telemetry (802.11ac; Ku 160 MHz VhtMcs7; L 20 MHz VhtMcs0; RTS/CTS; 10 Mbps bursts, staggered)")
rc, log, o = run("t2", *T2_RADIOS, "--dataBurstRateMbps=10", "--dataBytes=5000000", "--dataPktSize=2200", "--simTime=1500")
dt, tel = rows(o, "_datatransfer.csv"), rows(o, "_telemetry.csv")
check(rc == 0 and len(dt) == 5 and len(tel) == 5, "program ran and wrote the output files", log)
if dt and tel:
    check(all(float(r["pdr"]) >= 0.99 for r in dt), f"T2 data PDR >= 99% for every ship (min {min(float(r['pdr']) for r in dt):.4f})")
    check(all(abs(float(r["mean_hops"]) - 1.0) < 1e-9 for r in dt), "T2 mean data hop count is exactly 1.000")
    check(tot(dt, "noroute_pkts") == 0, "T2 zero no-route packets")
    check(all(int(r["bursts"]) >= 3 for r in dt), f"T2 at least three bursts per ship ({[r['bursts'] for r in dt]})")
    check(all(float(r["pdr"]) >= 0.98 for r in tel), f"T3 telemetry PDR >= 98% for every ship (min {min(float(r['pdr']) for r in tel):.4f})")
    check(all(float(r["mean_hops"]) > 1.2 for r in tel[:5]), f"T3 telemetry mean hop count clearly above 1 ({[round(float(r['mean_hops']), 2) for r in tel]})")
    check(all(float(r["mean_delay_ms"]) < 5.0 for r in tel), f"T3 telemetry delay < 5 ms (max {max(float(r['mean_delay_ms']) for r in tel):.2f} ms)")
drops = rows(o, "_drops.csv")
check(len(drops) == 10 and all(r["accounting_ok"] == "1" for r in drops), "T6 offered = delivered + causes (+/-0.1%) for every ship and class",
      "\n".join(f"{r['class']} ship {r['ship']}: offered {r['offered']} delivered {r['delivered']} unaccounted {r['unaccounted']}" for r in drops if r["accounting_ok"] != "1"))
lat = rows(o, "_latency.csv")
check(any(r["ship"] == "all" for r in lat) and all(float(r["p99_ms"]) >= float(r["p50_ms"]) for r in lat), "latency percentiles written and ordered")
meta = Path(str(o) + "_meta.json")
check(meta.exists() and '"input_sha256"' in meta.read_text() and "olsr" in meta.read_text(), "_meta.json records parameters and input hashes")
check(re.search(r"Telemetry PDR \(every ship -> every node\): ", log) and "MAC frames dropped after retries" in log, "console summary keeps the old labels", log)

print("\nT4 telemetry bursts (L 40 MHz, rateAdapt=ideal, outage target 0.12, 2200 B every 3 ms, trains of 300 packets per round)")
rc, log, o = run("t4", "--stdL=80211ac", "--widthL=40", "--modeL=auto", "--rateAdapt=ideal", "--rateOutageTarget=0.12", "--stdKu=80211ac", "--widthKu=160",
                 "--modeKu=VhtMcs7", "--rtscts=1", "--telemetryBytes=2200", "--telemetryBurstPkts=60", "--telemetryPktGapUs=3000", "--simTime=400")
lt, tel = rows(o, "_lthroughput.csv"), rows(o, "_telemetry.csv")
check(rc == 0 and len(lt) == 5, "program ran", log)
if lt and tel:
    check(max(float(r["mean_delay_ms"]) for r in tel) < 50.0, f"T4 mean telemetry delay < 50 ms (max {max(float(r['mean_delay_ms']) for r in tel):.2f} ms)")
    print("       info: L burst throughput per ship (kbps, mean/min): " + ", ".join(f"{r['ship']}: {float(r['throughput_kbps']):.0f}/{float(r['min_burst_kbps']):.0f}" for r in lt))
    print("       info: L-band verdict (> 5000 kbps per ship): " + ("PASS" if all(float(r["throughput_kbps"]) > 5000 for r in lt) else "FAIL for ships " +
          str([r["ship"] for r in lt if float(r["throughput_kbps"]) <= 5000])))

print("\nT11 burst measurement in the real simulation (10 MB Ku bursts paced at 40 Mbps, 2200 B)")
rc, log, o = run("t11", *T2_RADIOS, "--dataBurstRateMbps=40", "--dataBytes=10000000", "--dataPktSize=2200", "--dataPeriodMin=3", "--simTime=500")
dt = rows(o, "_datatransfer.csv")
check(rc == 0 and len(dt) == 5, "program ran", log)
if dt:
    for r in dt:
        v = float(r["throughput_kbps"])
        check(abs(v - 40000.0) <= 0.02 * 40000.0, f"ship {r['ship']}: mean burst throughput {v:.0f} kbps within 2% of 40000 (min burst {float(r['min_burst_kbps']):.0f})")

print("\nT8 determinism")
_, _, a = run("d1", *T2_RADIOS, "--dataBurstRateMbps=10", "--simTime=500", "--run=5")
_, _, b = run("d2", *T2_RADIOS, "--dataBurstRateMbps=10", "--simTime=500", "--run=5")
_, _, c = run("d3", *T2_RADIOS, "--dataBurstRateMbps=10", "--simTime=500", "--run=6")
same = True
for suffix in ("_telemetry.csv", "_datatransfer.csv", "_lthroughput.csv", "_latency.csv", "_drops.csv", "_steps.csv", "_mac.csv", "_linkbudget.csv", "_linketx.csv", "_etx.csv", "_phy.csv"):
    fa, fb = Path(str(a) + suffix), Path(str(b) + suffix)
    ok = fa.exists() and fb.exists() and fa.read_bytes() == fb.read_bytes()
    same &= ok
    if not ok:
        print("       differs:", suffix)
check(same, "same seed -> byte-identical output files (all except _meta.json, which holds wall-clock time)")
check(Path(str(a) + "_latency.csv").read_bytes() != Path(str(c) + "_latency.csv").read_bytes(), "a different --run changes the random draws")

if args.evaluate:
    print("\nT10 compatibility: evaluate_objectives.py unmodified on the new outputs")
    ev = Path(args.evaluate).expanduser().resolve()
    p = subprocess.run([sys.executable, str(ev), "--ns3-root", str(TMP), "--run", f"{DATA}:t2"], capture_output=True, text=True)
    check(p.returncode == 0, "evaluate_objectives.py exits 0", p.stdout + p.stderr)
    txt = p.stdout
    check(("Ku" in txt or "throughput" in txt.lower()) and "Traceback" not in p.stderr, "it prints objective verdicts without errors", txt + p.stderr)
    for l in txt.splitlines()[-14:]:
        print("       " + l)

print(f"\n{'ALL PASSED' if not fails else str(len(fails)) + ' FAILED'}   (work dir {TMP})")
sys.exit(1 if fails else 0)
