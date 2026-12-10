# Acceptance test report

**Provenance.** Numbers below were measured by the author in a Linux development sandbox (1 CPU core) against ns-3-dev commit
`230ea2a3f300adb17d56cf17fe612c2646df668e`, on the committed 5-ship reference dataset (`tests/data/reference`, SHA-256 of `nodes.csv`
`8ae53652...57c`, `links.csv` `7804155f...765`), with the `deliv3` sources, which are byte-identical to `deliv4/src`. The project owner reports that
all tests other than T9 pass on their own machine. The author did not run `run_pipeline.py` / `run_replications.py` end to end.
Where a figure is a range it is the min-max over ships.

| test | criterion | result | status |
|---|---|---|---|
| T1 input validation | malformed, truncated, mismatched files give clear fatal errors | every T1 case passes (`make test`); reference dataset loads clean with the recorded hashes | pass |
| T2 low load | 802.11ac, Ku 160 MHz VhtMcs7, L 20 MHz VhtMcs0 (re-baselined), RTS/CTS, 10 Mbps bursts: data PDR >= 99%, mean data hops exactly 1.000, zero no-route | data PDR >= 99.93% for every ship; mean data hops 1.000; 0 no-route packets; at least 3 bursts per ship | pass |
| T3 telemetry multi-hop | PDR >= 98%, hops clearly above 1 (old program: 1.74), delay < 5 ms | PDR 100% for every ship; mean hops 1.4-1.8; worst per-ship mean delay 1.07 ms | pass |
| T4 telemetry bursts | mean telemetry delay < 50 ms at ~5 Mbps per ship | mean delay 1.4 ms (40 MHz, `rateAdapt=ideal`, outage target 0.12, 2200 B every 3 ms) | pass |
| T5 routing assertion | no route to a Ku address has an L-band next hop in any dump | 12 steps audited; 25/25 L routes present, 14 multi-hop (graph expects 14); no Ku destination or Ku next hop in any dump; the unpinned layout is caught (negative control) | pass |
| T6 loss accounting | offered = delivered + causes within 0.1% per flow | `accounting_ok` = 1 for every ship and class in the T2 run and in the objective runs (unaccounted 0) | pass |
| T7 propagation | two-ray, P.527-6 permittivity, Ament, Nakagami, pointing, outage vs the old implementation within 0.1 dB | 1214 golden rows match to 1e-6 (dB) / 1e-6 (probability). The reference is the old math transcribed by hand | pass |
| T8 determinism | same seed and inputs give identical files | byte-identical for all outputs except `_meta.json` (wall-clock time); a different `--run` changes the random draws | pass |
| T9 scale | 30-ship run with Ku and L verdicts | not run: waived by the project owner | waived |
| T10 compatibility | `evaluate_objectives.py`, `run_pipeline.py`, `run_replications.py` run on the new outputs | `evaluate_objectives.py` runs unmodified. The two runners were patched on purpose (thresholds -100 dBm / 50 ms, multi-file support) and were not exercised end to end by the author | partial (see note) |
| T11 burst measurement | synthetic 10 MB burst within 2% of the expected rate, Ku and L methods | unit tests for both methods pass; in the real simulation, 10 MB Ku bursts paced at 40 Mbps measure 39.8-40.0 Mbps per ship | pass |

## Objective status on the reference dataset (informational)

5 ships, objective traffic: Ku 2200 B packets paced at 40 Mbps in 10 MB bursts; L-band 2200 B every 3 ms in trains of 60 packets per destination; Ku 802.11ac 160 MHz VhtMcs7;
L 40 MHz with `rateAdapt=ideal` and `--rateOutageTarget=0.12`; RTS/CTS on; simulated 1500 s.

| objective | target | measured | status |
|---|---|---|---|
| received signal | >= -100 dBm on every link in use | worst link -83.3 dBm (L, ship 0 - UAV, step 0, default radios) | pass |
| latency | < 50 ms one way, mesh only | telemetry mean 0.87 ms, p99 2.4 ms; single-packet maximum 108 ms (interleave) / 364 ms (`dest` order) | mean and p99 pass; maxima exceed 50 ms |
| Ku throughput | > 33.33 Mbps per ship | per-ship mean 39.9 Mbps; sum 199.7 Mbps | pass |
| L-band throughput | > 5 Mbps per ship | per-ship mean 5.88 Mbps; worst round 5.35 Mbps | pass (with interleave order) |
| ETX | < 2.2 per route | worst route 2.386 at this load (routes through the UAV, 2.27-2.38); worst route 1.996 at low load | **fail at objective L-band load** |

The `--rateOutageTarget=0.12` needed for ship 0's 44.6 km L link at 40 MHz and the ETX limit are in tension; per-link ETX under load is 1.18-1.33, more than outage alone explains (collisions, hidden terminals).

## Deviations from the scope, and decisions taken

1. **Control mode.** For HT/VHT/HE the control frames use the highest legacy rate in {6, 12, 24} Mbps not above the data rate, not "the same mode as data" (ns-3 fails the RTS/CTS exchange completely with VhtMcs0 at 20 MHz as control mode). 802.11a keeps "same as data".
2. **T2/T3 L-band mode** re-baselined to 20 MHz VhtMcs0 (the owner's decision); the originally specified 40 MHz VhtMcs3 gives ships 0 and 4 negative margin.
3. **Bursts are staggered**; `--burstSync=1` is rejected and `--burstJitterMs` is accepted but unused (owner's decision).
4. **Throughput counts application payload bytes**; the old program counted IP bytes (28 B more per packet).
5. **Ku aggregate = sum of per-ship `throughput_kbps`**, whether or not bursts overlap; no separate aggregate file.
6. **Runners patched**, not "unmodified" (owner's decision): `deliv2/tools/update_runners.py`.
7. **PHY thresholds** lowered to -101 dBm (`--phyMinRssiDbm`) because ns-3's -82 dBm defaults reject links the -100 dBm objective requires.
8. **ARP:** the first packets of a burst after an idle period are dropped while ARP resolves (0.7% of a 500 KB burst); counted as `ip_drop`; `--arpQueue` exposes ns-3's pending-queue size.
9. **Static L route removed** in the pinned layout (an L packet without an OLSR route is a clean no-route).
10. **Telemetry order default = interleave**, from one comparison on one dataset and seed: PDR 99.968% vs 99.818%, worst delay 108 vs 364 ms, ship 0's worst-round throughput 5353 vs 1644 kbps; mean delay, p95, p99, ETX and MAC failures equal.
11. **New flags** beyond the scope: `nUav`, `rxMinDbm`, `phyMinRssiDbm`, `noiseDensityDbmHz`, `pointCoeffDb`, `pointCapDb`, `beamK`, `asymFactor`, `minSum`, `assertRoutes`, `arpQueue`, `drainS`, `rateOutageTarget`, `kuTargetMbps`, `lTargetMbps`, `telemetryOrder`, and the values `auto` for `--modeL/--modeKu`.
12. **T7 reference** is the old propagation math transcribed by hand (`tests/golden/old_reference.cc`), not extracted by script and not run inside ns-3.

## Performance (single core)

300 simulated seconds of 5-ship objective load take about 48 s of wall clock (1500 s: 265 s). Packet simulation is about 98% of that; loss-attribution tracing, link refresh and ETX tracing are negligible (a routing-only run takes 0.8 s per 300 s); fading is about 12%.

## Not covered

T9 (waived); multi-UAV traffic (data goes to the first UAV); an AODV L-route audit and per-route ETX; real propagation delay; an A/B test of `--telemetryQos`; Ku channel plans other than one shared channel.
