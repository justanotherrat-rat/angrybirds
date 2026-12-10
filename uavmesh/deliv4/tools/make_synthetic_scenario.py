#!/usr/bin/env python3
"""Write a small nodes.csv/links.csv in the losGenerationBands.export_for_ns3 format (smoke tests only)."""
import csv, math, os, random, sys
out = sys.argv[1] if len(sys.argv) > 1 else "build/synth"
n_ships = int(sys.argv[2]) if len(sys.argv) > 2 else 5
steps = int(sys.argv[3]) if len(sys.argv) > 3 else 3
step_s = 300
random.seed(1)
os.makedirs(out, exist_ok=True)
base = [(random.uniform(0, 30000), random.uniform(0, 30000), random.uniform(20, 30)) for _ in range(n_ships)]
nodes_rows, links_rows = [], []
for k in range(steps):
    pts = [(x + 2000 * k, y - 1500 * k, z) for x, y, z in base] + [(15000 + 2000 * k, 15000 - 1500 * k, 3000.0)]
    for n, p in enumerate(pts):
        nodes_rows.append([k, k * step_s, n, *p])
    for i in range(len(pts)):
        for j in range(i + 1, len(pts)):
            d = math.dist(pts[i], pts[j])
            if d < 45000: links_rows.append([k, k * step_s, i, j, "L", d])
            if j == n_ships and d < 45000: links_rows.append([k, k * step_s, i, j, "Ku", d])
for name, hdr, rows in (("nodes.csv", ["step", "t_s", "node", "x", "y", "z"], nodes_rows),
                        ("links.csv", ["step", "t_s", "i", "j", "band", "dist_m"], links_rows)):
    with open(os.path.join(out, name), "w", newline="") as f:
        w = csv.writer(f, lineterminator="\n"); w.writerow(hdr); w.writerows(rows)
