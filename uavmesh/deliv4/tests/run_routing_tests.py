#!/usr/bin/env python3
"""
Routing acceptance tests (T3 routing half, T5, determinism, removed flags) for the built ns-3 program.

  python3 tests/run_routing_tests.py --ns3-root ~/ns-3-dev [--sync] [--dataset <dir with nodes.csv/links.csv>]

The program must be synced into <ns3-root>/scratch/uav_mesh_eval/ and BUILT. Pass --sync to have this
script do that for you (copy ../src/*.{cc,h}, `./ns3 configure` if the file set changed,
`./ns3 build uav_mesh_eval_main`). Without --sync it only checks and tells you what is missing.
Each case then runs the real program and parses its output; a failing case prints the program's output.
"""
import argparse, filecmp, glob, re, shutil, subprocess, sys, tempfile
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--ns3-root", required=True)
ap.add_argument("--dataset", default=str(Path(__file__).resolve().parent / "data" / "reference"))
ap.add_argument("--sync", action="store_true", help="copy sources into ns-3 scratch, configure and build")
args = ap.parse_args()
ROOT, DATA = Path(args.ns3_root).expanduser().resolve(), Path(args.dataset).resolve()
TMP = Path(tempfile.mkdtemp(prefix="uavmesh_rt_"))
SRC = Path(__file__).resolve().parents[1] / "src"
SCRATCH = ROOT / "scratch" / "uav_mesh_eval"
fails = []


def die(msg):
    print("\nSETUP PROBLEM: " + msg)
    sys.exit(2)


def sh(cmd, **kw):
    return subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, **kw)


def prepare():
    if not (ROOT / "ns3").is_file():
        die(f"{ROOT}/ns3 not found - is --ns3-root an ns-3 checkout?")
    wanted = {p.name: p for p in SRC.iterdir() if p.suffix in (".cc", ".h")}
    have = {p.name for p in SCRATCH.iterdir()} if SCRATCH.is_dir() else set()
    stale = [n for n in have if n.endswith((".cc", ".h")) and n not in wanted]
    differs = [n for n, p in wanted.items() if n not in have or not filecmp.cmp(p, SCRATCH / n, shallow=False)]
    if args.sync:
        SCRATCH.mkdir(parents=True, exist_ok=True)
        for n in differs:
            shutil.copy2(wanted[n], SCRATCH / n)
        for n in stale:
            (SCRATCH / n).unlink()
        print(f"sync: {len(wanted)} sources, {len(differs)} copied, {len(stale)} stale removed")
        if differs or stale or "uav_mesh_eval_main" not in sh(["./ns3", "show", "targets"]).stdout:
            print("running ./ns3 configure ...")
            p = sh(["./ns3", "configure"])
            if p.returncode:
                die("./ns3 configure failed:\n" + (p.stdout + p.stderr)[-3000:])
        print("running ./ns3 build uav_mesh_eval_main (first build can take a few minutes) ...")
        p = sh(["./ns3", "build", "uav_mesh_eval_main"])
        if p.returncode:
            die("build failed. Send me the FIRST error below:\n" + "\n".join(
                l for l in (p.stdout + p.stderr).splitlines() if "error" in l.lower())[:3000] or (p.stdout + p.stderr)[-3000:])
    else:
        if differs or stale or not SCRATCH.is_dir():
            die(f"{SCRATCH} is missing or out of date ({len(differs)} files differ). Re-run with --sync, or copy "
                f"{SRC}/*.cc and *.h there, then ./ns3 configure && ./ns3 build uav_mesh_eval_main")
        if "uav_mesh_eval_main" not in sh(["./ns3", "show", "targets"]).stdout:
            die("ns-3 does not know the target uav_mesh_eval_main yet: run ./ns3 configure (or use --sync)")
    if not glob.glob(str(ROOT / "build" / "scratch" / "uav_mesh_eval" / "*uav_mesh_eval_main*")):
        die("target is not built: run ./ns3 build uav_mesh_eval_main (or use --sync)")
    # smoke run: the program must start and process the dataset at all
    smoke = TMP / "smoke"
    p = sh(["./ns3", "run", f"uav_mesh_eval_main --dir={DATA} --out={smoke} --simTime=100", "--no-build"])
    if p.returncode not in (0, 3) or "[scenario]" not in p.stdout:
        die(f"the program does not run (exit {p.returncode}). Its output:\n" + (p.stdout + p.stderr)[-3000:])
    print("setup OK: sources synced, built, and the program runs on the dataset\n")


def run(name, *flags, sim=700):
    out = TMP / name
    cmd = f"uav_mesh_eval_main --dir={DATA} --out={out} --simTime={sim} " + " ".join(flags)
    p = subprocess.run(["./ns3", "run", cmd, "--no-build"], cwd=ROOT, capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr, out


def check(cond, msg, log=None):
    print(("  ok   " if cond else "  FAIL ") + msg)
    if not cond:
        fails.append(msg)
        if log:
            print("       --- program output (last lines) ---")
            for l in log.strip().splitlines()[-12:]:
                print("       " + l)


prepare()
print("T5 / T3-routing: pinned OLSR layout, every step audited")
rc, log, out = run("pin", "--printRoutes=1", sim=3600)
check(rc == 0 and "audit OK" in log, "audit passes (exit 0)", log)
steps = re.findall(r"step (\d+): (\d+)/(\d+) reachable ship->node L routes present, (\d+) multi-hop \(graph expects (\d+)\), mean hops ([\d.]+)", log)
check(len(steps) == 12, f"12 steps audited (found {len(steps)})", log)
if len(steps) == 12:  # dependent checks only mean something when every step was audited
    check(all(a == b for _, a, b, _, _, _ in steps), "every LoS-reachable telemetry destination has a route")
    check(all(m == e and int(e) > 0 for _, _, _, m, e, _ in steps), "multi-hop route count equals what the LoS graph requires (and is > 0)")
    check(all(float(h) > 1.2 for *_, h in steps), "mean hop count clearly above 1 (a hop count of exactly 1 would fail)")
check(len(re.findall(r"5/5 ship->UAV Ku addresses routed directly", log)) == 12, "ship->UAV Ku addresses routed directly out of Ku at every step", log)
dumpfile = Path(str(out) + "_routes.txt")
check(dumpfile.exists(), "routing dump written (--printRoutes=1)", log)
dump = dumpfile.read_text() if dumpfile.exists() else ""
check(bool(dump), "routing dump is not empty")
check("dest 10.1.2." not in dump, "T5: no routing-dump entry has a Ku destination")
check("via 10.1.2." not in dump, "T5: no routing-dump entry has a Ku next hop")
check(not re.search(r"dest 10\.1\.2\.\d+ via 10\.1\.1\.", dump), "T5: no route to a Ku address has an L-band next hop")

print("negative control: unpinned OLSR must be CAUGHT by the audit (the original bug)")
rc, log, _ = run("nopin", "--pinDataKu=0")
check(rc == 3 and "AUDIT FAILED" in log and re.search(r"route to Ku address 10\.1\.2\.\d+ has L-band next hop", log) is not None,
      "unpinned layout fails with exit 3 and names the L-band next hop")

print("re-baselined T2 radio settings (802.11ac, Ku 160 MHz VhtMcs7, L 20 MHz VhtMcs0, RTS/CTS)")
rc, log, _ = run("t2", "--stdL=80211ac", "--widthL=20", "--modeL=VhtMcs0", "--stdKu=80211ac", "--widthKu=160",
                 "--modeKu=VhtMcs7", "--rtscts=1")
check(rc == 0 and "audit OK" in log, "routing audit passes")
check("NEGATIVE MARGIN" not in log, "no negative-margin link at step 0")

print("AODV: Ku-direct only (L tables are on demand and are NOT audited yet)")
rc, log, _ = run("aodv", "--routing=aodv")
check(rc == 0 and "Ku-direct check passed" in log and "NOT performed" in log, "Ku-direct passes and the missing L audit is stated")

print("determinism")
_, _, o1 = run("d1", "--printRoutes=1", "--run=7")
_, _, o2 = run("d2", "--printRoutes=1", "--run=7")
for suffix in ("_routes.txt", "_linkbudget.csv"):
    f1, f2 = Path(str(o1) + suffix), Path(str(o2) + suffix)
    check(f1.exists() and f2.exists() and f1.read_bytes() == f2.read_bytes(), f"same seed -> identical {suffix}")

print("removed flags are rejected")
rc, log, _ = run("rm", "--dataRateMbps=5")
check(rc != 0 and "has been removed" in log, "--dataRateMbps rejected with a clear error")

print(f"\n{'ALL PASSED' if not fails else str(len(fails)) + ' FAILED'}   (work dir {TMP})")
sys.exit(1 if fails else 0)
