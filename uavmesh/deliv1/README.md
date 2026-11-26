# deliv1 - input loader, propagation model, link-budget report (T1, T7)

Pure C++17, no ns-3 dependency yet, so every piece is unit-testable. Later milestones add the
ns-3 modules (wifi/channel, routing, traffic, statistics) on top of these sources.

    make test                 # run from this folder; builds with -Wall -Wextra -Wpedantic -Werror and runs T1 + T7
    make all                  # also builds build/linkbudget
    python3 tools/make_synthetic_scenario.py build/synth
    ./build/linkbudget --dir=build/synth --out=build/synth_out

`linkbudget` prints the scenario summary (nodes, steps, per-step L/Ku edge counts, SHA-256 of both
files), writes `<out>_linkbudget.csv` (columns exactly as in the scope) and prints the step-0 margin
report. Exit code 2 means at least one step-0 link has negative margin.

## Layout
| file | content |
|---|---|
| `src/sha256.h` | SHA-256 for input fingerprints (checked against `sha256sum`) |
| `src/params.*` | every flag of Section 10 with its default; typed radio/channel parameters; MCS SNR table |
| `src/scenario.*` | loader + validation (T1) |
| `src/propagation.*` | FSPL, two-ray, permittivity, Ament, Nakagami m, pointing, incomplete gamma, outage |
| `src/linkbudget.*` | per-edge budget, CSV writer, start-up margin report |
| `tests/` | T1 (input), T7 (propagation analytic tests + golden-table comparator) |

## Model (ported from the old uav_mesh_eval.cc v6; every formula is compared against it)
* FSPL(r) = 20log10(4 pi r f / c).
* Sea-water permittivity: ITU-R P.527-6 eqs (6)-(27) exactly as in the old code; eps = eps' - j eps''.
  Temperature clamped to -4..40 C and salinity to 0..40 ppt (clamped, not extrapolated).
* Two-ray: r1, r2 from flat-earth image geometry; heights floored at 0.1 m, d at 1 m; Fresnel
  reflection (polV) x Ament roughness (Douglas table); dPhi = 2 pi (r2-r1)/lambda, or the asymptotic
  4 pi h1 h2/(lambda d) when d > 20 (h1+h2); |sum| clamped at 0.001.
* Nakagami m = (K+1)^2/(2K+1); outage = P(m, m*10^(-margin/10)) with the old cutoff: margin <= -10 dB
  is reported as exactly 1.0 (run_replications.py treats outage >= 1 as "no usable link").
* Pointing: loss per end = min(30, 12 (err/bw)^2), bw = sqrt(27000/G). `point_loss_db` is the old
  UNCAPPED mean 12 * 2 sigma^2 / bw^2, summed over both ends (an exact capped mean is available as
  `meanPointingLossCappedDb`, reference only).
* rx_dbm = tx + g_i + g_j - two_ray - pointing, weaker of the two directions (identical to the old
  ship-side-tx figure with default powers); snr = rx - (-174 + 10log10(width) + NF).
  Horizontal range for the two-ray model is derived from dist_m exactly as the old report did.
* Required SNR precedence (old MinSnrDbForMode): `--reqSnrLDb/--reqSnrKuDb` > MCS table when the mode
  contains "Mcs" (index clamped to 11) > `--reqSnrDb`. Legacy OfdmRate modes therefore use
  `--reqSnrDb` for every rate. A non-802.11a standard with the legacy default mode gets MCS 7.
* `_linkbudget.csv` rows follow links.csv order; numbers use the old fixed formats (2 decimals,
  outage 6 decimals). With `--useUav=0` UAV edges are skipped, as in the old report.

## T7 status
`tests/golden/old_reference.cc` is the old propagation math transcribed verbatim (ns-3 removed).
`make golden` regenerates `tests/golden/old_impl_table.csv` (1,214 rows: two-ray over bands, heights,
ranges, sea states, polarisations, temperature/salinity incl. out-of-range clamping; permittivity;
Ament; Nakagami; pointing; outage). `make test` compares the new code to it (1e-6 dB / 1e-6 prob).
Caveat: the reference was re-typed from the pasted listing, not extracted by script and not run
inside ns-3.

## Assumptions still open
* `gainKuUav` default 25 dBi (old code and flag list) although the scope table says 30.
* Tx power flags are watts (old code: `WattsToDbm`).
* `--stepS` mismatch with the CSV t_s is fatal; `--nUav` (default 1) is new.
* Distance mismatch (> 1 m) between dist_m and positions is a warning.

## Reference dataset
`tests/data/reference/{nodes,links}.csv` is the real 5-ship scenario (12 steps, 8 L + 5 Ku edges per
step). Hashes are in `SHA256SUMS` and asserted by test `T1_reference_dataset_is_unchanged_and_loads`.

## Runner scripts
The runner patch script (`update_runners.py`: -100 dBm / 50 ms thresholds and multi-file ns-3 support)
now lives in `../deliv2/tools/`, because the multi-file ns-3 program only exists from deliverable 2
and the first version of the script had the wrong run-target name. Neither runner ever passed the
removed `--dataRateMbps` / `--lbandRateMbps`.

This folder is the frozen deliverable 1: standalone C++17, no ns-3 needed. `../deliv2` contains these
same modules (plus new network-level flags in `params.*`) together with the ns-3 program.
