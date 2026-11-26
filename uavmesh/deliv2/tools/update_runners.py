#!/usr/bin/env python3
"""
update_runners.py -- apply the agreed runner changes to YOUR run_pipeline.py / run_replications.py.

  python3 tools/update_runners.py path/to/run_pipeline.py path/to/run_replications.py

What it changes (each edit is an exact-text replacement that must match exactly once; if any anchor
is missing the script stops WITHOUT writing anything, and a .bak copy is kept when it does write):

  run_replications.py
    * SIGNAL_MIN_DBM  -70 -> -100 dBm and LATENCY_MAX_MS 20 -> 50 ms (the scope's objectives).
  run_pipeline.py (and run_replications.py, which imports it)
    * multi-file ns-3 program support. Default behaviour is unchanged (a single uav_mesh_eval.cc next
      to the scripts is copied to scratch/ as before). If <scripts>/uavmesh/deliv<N>/src/uav_mesh_eval_main.cc
      exists (the highest N wins), or --cc-file points at a DIRECTORY, every *.cc / *.h in that directory is mirrored into
      <ns3-root>/scratch/uav_mesh_eval/ (changed files only, stale files removed; `./ns3 configure`
      is run when the file set changed) and run as scratch/uav_mesh_eval/uav_mesh_eval_main.

Neither script ever passed --dataRateMbps / --lbandRateMbps, so nothing needs removing there.
Re-running the script is safe: already-applied edits are skipped.
"""
import shutil
import sys
from pathlib import Path

HELPERS = '''PROGRAM_NAME = "uav_mesh_eval"  # scratch/<PROGRAM_NAME>/ for the multi-file layout
MAIN_STEM = "uav_mesh_eval_main"  # ns-3 names a scratch-subdirectory target after the file holding main()


def resolve_ns3_program(cc_arg, here: Path) -> Path:
    """--cc-file wins (file OR directory). Otherwise use the newest multi-file tree
    <here>/uavmesh/deliv<N>/src (highest N) that contains uav_mesh_eval_main.cc, then the flat layout
    <here>/uavmesh/src, else the legacy single file <here>/uav_mesh_eval.cc."""
    if cc_arg:
        return Path(cc_arg)

    def deliv_no(p: Path) -> int:
        tag = p.parent.parent.name  # "deliv2"
        return int(tag[5:]) if tag.startswith("deliv") and tag[5:].isdigit() else -1

    found = sorted((here / "uavmesh").glob("deliv*/src/uav_mesh_eval_main.cc"), key=deliv_no)
    if found:
        return found[-1].parent
    flat = here / "uavmesh" / "src"
    if (flat / "uav_mesh_eval_main.cc").is_file():
        return flat
    return here / "uav_mesh_eval.cc"


def sync_ns3_program(program: Path, ns3_root: Path) -> Path:
    """Single file -> sync_scratch_file (unchanged behaviour). Directory -> mirror its *.cc / *.h
    (flat) into <ns3_root>/scratch/uav_mesh_eval/, copying only changed files so ns-3 does not
    rebuild needlessly, and deleting stale sources (a leftover second main() would break the build).
    Returns the scratch path; its .stem is the name passed to `./ns3 run scratch/<name>`."""
    if program.is_file():
        return sync_scratch_file(program, ns3_root)
    scratch_dir = ns3_root / "scratch"
    if not scratch_dir.is_dir():
        raise FileNotFoundError(
            f"{scratch_dir} does not exist - is --ns3-root really an ns-3 checkout?")
    legacy = scratch_dir / f"{PROGRAM_NAME}.cc"
    if legacy.exists():
        print(f"[pipeline] WARNING: {legacy} (single-file layout) still exists next to the "
              f"scratch/{PROGRAM_NAME}/ directory; ns-3 will see two programs with one name. "
              f"Delete it.")
    dest = scratch_dir / PROGRAM_NAME
    before = {p.name for p in dest.iterdir() if p.suffix in (".cc", ".h")} if dest.exists() else None
    dest.mkdir(exist_ok=True)
    wanted = {p.name: p for p in sorted(program.iterdir()) if p.suffix in (".cc", ".h")}
    if not any(n.endswith(".cc") for n in wanted):
        raise FileNotFoundError(f"no .cc files in {program}")
    copied = removed = 0
    for name, src in wanted.items():
        target = dest / name
        if not (target.exists() and filecmp.cmp(src, target, shallow=False)):
            shutil.copy2(src, target)
            copied += 1
    for old in dest.iterdir():
        if old.suffix in (".cc", ".h") and old.name not in wanted:
            old.unlink()
            removed += 1
    print(f"[pipeline] {dest}: {len(wanted)} sources, {copied} copied, {removed} stale removed")
    if before is None or before != set(wanted):
        # ns-3 only globs scratch sources at configure time: a new directory or a changed file set
        # is invisible ("Target to build does not exist") until it is reconfigured.
        print("[pipeline] scratch source set changed -> ./ns3 configure")
        subprocess.run(["./ns3", "configure"], cwd=ns3_root, check=True)
    return dest


def ns3_target_name(scratch_dest: Path) -> str:
    """Name to pass after `scratch/` in `./ns3 run`. A directory layout runs as
    scratch/<dir>/<main file stem>; a single file runs as scratch/<stem> (unchanged behaviour)."""
    if scratch_dest.is_dir():
        return f"{scratch_dest.name}/{MAIN_STEM}"
    return scratch_dest.stem


def run_ns3(ns3_root: Path, scratch_name: str, export_dir: Path, out_prefix: str,
'''

EDITS = {
    "run_pipeline.py": [
        ("def run_ns3(ns3_root: Path, scratch_name: str, export_dir: Path, out_prefix: str,\n",
         HELPERS),
        ('    cc_file = Path(args.cc_file) if args.cc_file else here / "uav_mesh_eval.cc"\n',
         "    cc_file = resolve_ns3_program(args.cc_file, here)\n"),
        ("    scratch_dest = sync_scratch_file(cc_file, ns3_root)\n",
         "    scratch_dest = sync_ns3_program(cc_file, ns3_root)\n"),
        ('    scratch_name = scratch_dest.stem  # "uav_mesh_eval"\n',
         "    scratch_name = ns3_target_name(scratch_dest)\n"),
    ],
    "run_replications.py": [
        ("SIGNAL_MIN_DBM = -70.0\n", "SIGNAL_MIN_DBM = -100.0\n"),
        ("LATENCY_MAX_MS = 20.0\n", "LATENCY_MAX_MS = 50.0\n"),
        ('    cc_file = Path(args.cc_file) if args.cc_file else here / "uav_mesh_eval.cc"\n',
         "    cc_file = run_pipeline.resolve_ns3_program(args.cc_file, here)\n"),
        ("    scratch_dest = run_pipeline.sync_scratch_file(cc_file, ns3_root)\n",
         "    scratch_dest = run_pipeline.sync_ns3_program(cc_file, ns3_root)\n"),
        ("    scratch_name = scratch_dest.stem\n",
         "    scratch_name = run_pipeline.ns3_target_name(scratch_dest)\n"),
    ],
}


def patch(path: Path, edits):
    text = path.read_text()
    todo = []
    for old, new in edits:
        if new in text and old not in text.replace(new, ""):
            continue  # already applied
        n = text.count(old)
        if n != 1:
            raise SystemExit(f"{path.name}: anchor found {n} times (expected 1), nothing written:\n"
                             f"  {old.strip().splitlines()[0]}")
        todo.append((old, new))
    for old, new in todo:
        text = text.replace(old, new, 1)
    return text, len(todo)


def main():
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    paths = {Path(a).name: Path(a) for a in sys.argv[1:]}
    if set(paths) != set(EDITS):
        raise SystemExit("expected run_pipeline.py and run_replications.py")
    results = {name: patch(paths[name], EDITS[name]) for name in EDITS}  # validate everything first
    for name, (text, n) in results.items():
        if n:
            shutil.copy2(paths[name], str(paths[name]) + ".bak")
            paths[name].write_text(text)
        print(f"{name}: {n} edit(s) applied" + ("" if n else " (already up to date)"))


if __name__ == "__main__":
    main()
