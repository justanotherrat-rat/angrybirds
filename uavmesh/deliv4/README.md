# uavmesh - ns-3 ship/UAV mesh evaluator (handover README)

Rewrite of `uav_mesh_eval.cc`. It replays the LoS scenario written by `losGenerationBands.py` (`nodes.csv`, `links.csv`) in ns-3, with
two independent Wi-Fi channels per scenario (L and Ku, every node has both radios), routing, traffic, measurement, loss attribution and ETX.
Target ns-3: ns-3-dev commit `230ea2a3f300adb17d56cf17fe612c2646df668e` (CMake, `./ns3 run`). This folder's `src/` is byte-identical to `deliv3/src`;
what is new here is this README and `ACCEPTANCE_REPORT.md`, and the scale test (T9) is not included.

## 1. Layout

| path | content |
|---|---|
| `src/scenario.*` | input loader and validation (T1), SHA-256 of both files |
| `src/params.*` | every flag with its default, typed radio/channel/traffic parameters, MCS SNR table |
| `src/propagation.*` | FSPL, two-ray sea reflection, P.527-6 permittivity, Ament roughness, Nakagami m, pointing loss, outage |
| `src/linkbudget.*` | offline link budget per LoS edge, start-up margin report, `_linkbudget.csv` |
| `src/rate_planner.*` | mode tables, airtime model, per-link best mode, `--modeL/--modeKu=auto`, target sweep, `_plan.csv` |
| `src/network_builder.*`, `fading_model.*`, `link_dynamics.*` | ns-3 nodes, mobility, channels, radios; per-packet fading; continuous loss refresh |
| `src/routing_setup.*` | addressing, routing layout (OLSR/AODV), route audit |
| `src/traffic.*`, `traffic_plan.*` | UDP senders and sinks, burst/round schedule |
| `src/measurement.*`, `drop_probes.*`, `mac_tracer.*`, `results.*` | statistics, loss attribution, MAC/ETX tracing, output files, console summary |
| `src/uav_mesh_eval_main.cc` | entry point |
| `tests/` | core unit tests (`make test`), ns-3 acceptance scripts, reference dataset, golden table |
| `tools/` | `linkbudget_main.cc` (standalone link-budget tool), `make_synthetic_scenario.py` |

The runner patch script lives in `../deliv2/tools/update_runners.py` (thresholds -100 dBm / 50 ms, multi-file ns-3 program support). The patched runners
use the highest-numbered `deliv<N>/src` that contains `uav_mesh_eval_main.cc`.

## 2. Build and run
```
cd <ns-3-dev>/angrybirds/uavmesh/deliv4
make test                                                         # core tests, no ns-3 needed
python3 tests/run_routing_tests.py --ns3-root <ns-3-dev> --sync   # copy to scratch, configure, build, routing tests
cd <ns-3-dev>
./ns3 run "uav_mesh_eval_main --dir=<export dir> --out=<prefix> [flags]" --no-build
```
In a multi-file scratch directory ns-3 names the target after the file containing `main()`, so the run name is `uav_mesh_eval_main`.
`--out` is a file prefix; all output files are `<prefix>_*.csv|txt|json`. Flags are `--name=value`; unknown flags and the removed `--dataRateMbps` /
`--lbandRateMbps` are rejected with a clear error. `--burstSync=1` is rejected (bursts are staggered).

## 3. Model equations (as implemented)

**Link budget** (offline, every LoS edge and step; also the basis of the start-up margin report)
```
rx_dbm(i->j) = Ptx_i + G_i + G_j - L_tworay - L_point          (reported value: the weaker of the two directions)
snr_db       = rx_dbm - ( -174 + 10 log10(width_Hz) + NF )      (NF = 7 dB; each doubling of width costs 3 dB)
```
**Free space:** `FSPL(r) = 20 log10(4 pi r f / c)`.

**Two-ray sea reflection** (flat-earth image geometry; heights from node z, floored at 0.1 m; horizontal distance d floored at 1 m)
```
r1 = sqrt(d^2 + (h1-h2)^2)      r2 = sqrt(d^2 + (h1+h2)^2)      psi = atan((h1+h2)/d)
dPhi = 2 pi (r2-r1)/lambda     or   4 pi h1 h2 /(lambda d)  when d > 20 (h1+h2)   (numerically stable asymptotic form)
rho  = Gamma(eps, psi, pol) * exp(-2 (2 pi sigma_h sin(psi)/lambda)^2)             (Fresnel coefficient x Ament roughness)
L_tworay = FSPL(r1) - 20 log10( max( |1 + rho e^{-j dPhi} r1/r2| , 0.001 ) )
Gamma_h = (sin psi - sqrt(eps - cos^2 psi)) / (sin psi + sqrt(eps - cos^2 psi))
Gamma_v = (eps sin psi - sqrt(eps - cos^2 psi)) / (eps sin psi + sqrt(eps - cos^2 psi))
```
`eps = eps' - j eps''` is the sea-water permittivity of ITU-R P.527-6 (Sec. 5.1.2, eqs. 6-27: double-Debye plus ionic conductivity), taken from the old
program; temperature is clamped to -4..40 C and salinity to 0..40 ppt. `sigma_h` by Douglas sea state 0..9: 0, 0.0125, 0.075, 0.21875, 0.46875, 0.8125,
1.25, 1.875, 2.875, 4.25 m (default state 3). Vertical polarisation by default (`--polV`).

**Per-packet fading:** unit-mean Nakagami-m power (gamma distributed), independent per packet and per band, applied after the matrix loss.
`m = (K+1)^2 / (2K+1)`, K = 6 dB ship-ship, 10 dB for links touching a UAV. `--fading=0` disables it.
**Outage** (link budget / planner): `P(snr_inst < req) = P(m, m * 10^((req - snr_mean)/10))`, the regularised lower incomplete gamma; margins of -10 dB
or worse are reported as exactly 1 (kept from the old program because `run_replications.py` treats outage >= 1 as "no usable link").

**Ku pointing loss:** per link and per end, a 2-axis Gauss-Markov error (RMS sigma per axis, correlation time tau):
`x' = rho x + sqrt(1-rho^2) sigma N(0,1)`, `rho = exp(-dt/tau)`; loss `min(30, 12 (theta/bw)^2)` dB with `bw = sqrt(27000/G_lin)` degrees.
The link-budget column `point_loss_db` is the old uncapped mean `12 * 2 sigma^2 / bw^2`, summed over both ends. L-band antennas are omnidirectional.

**Continuous refresh:** every `--refreshS` (5 s) each active link's loss is recomputed from the live, linearly interpolated positions; when the LoS graph says a
link appears or disappears (at snapshot times only) it fades linearly in dB over `--rampS` (20 s). A pair with no LoS has 250 dB loss.

**Required SNR per mode:** per-band `--reqSnrLDb/--reqSnrKuDb` > the MCS table when the mode contains "Mcs" (index clamped to 11) > `--reqSnrDb`.
MCS 0..11: 5, 8, 10, 13, 17, 21, 22, 23, 28, 30, 33, 35 dB. Legacy OfdmRate modes use `--reqSnrDb`.

**Wi-Fi:** fixed-rate `ConstantRateWifiManager` (or `IdealWifiManager` with `--rateAdapt=ideal`); channel width via the PHY channel settings; propagation delay is a
fixed 1 microsecond on purpose (tens of km of real delay break 802.11 ACK timeouts), so real maritime delay is NOT modelled. Control frames (RTS/CTS/ACK):
802.11a uses the data mode; HT/VHT/HE use the highest legacy rate in {6, 12, 24} Mbps not above the data rate (ns-3 fails the RTS/CTS exchange completely
with VhtMcs0 at 20 MHz as control mode). PHY detection thresholds (RxSensitivity, CcaSensitivity, preamble MinimumRssi) are all set to `--phyMinRssiDbm`
(-101 dBm); the ns-3 default of -82 dBm silently kills links the -100 dBm objective requires.

**Rate planner** (`rate_planner.*`; printed report, changes the run only for `--modeL=auto` / `--modeKu=auto`)
```
PHY rate = N_sd * bits_per_subcarrier / T_sym      (N_sd: VHT 52/108/234/468, HE 234/468/980/1960 for 20/40/80/160 MHz; T_sym 4 us, HE 13.6 us; 1 stream)
frame airtime = DIFS(34) + 67.5 backoff + [RTS + CTS + 2 SIFS] + PHY preamble + (MAC+LLC+IP+UDP overhead + payload)*8/rate + SIFS + ACK   (us; no aggregation)
best mode of a link = highest mode with per-attempt outage <= --rateOutageTarget (default 0.05)
```
`_plan.csv` lists every link's outage at every mode; the console prints the smallest target at which every link works and a sweep of targets.

**Throughput (objective metric):** per burst, delivered application payload bytes / (last packet received - first packet sent). Ku per ship: mean and minimum over its bursts;
the Ku aggregate is the sum of the per-ship `throughput_kbps`, whether or not bursts overlap. L-band per ship: the same over each telemetry round (all destinations), a relayed packet
counted once at its final destination. Offered packets come from the settings, so packets that never reach the wire count as lost.

## 4. Parameters, assumptions and placeholders

Values marked **placeholder** are assumptions, not measurements. Replace them with real hardware figures before drawing conclusions about absolute margins.

### 4.1 `run_pipeline.py` parameters

The following options belong to `run_pipeline.py` itself. Pass ns-3 options not listed here as extra `--name=value` arguments; they are forwarded unchanged.

| parameter (flag) | default | stage | purpose |
|---|---|---|---|
| `--sim-time` | `60` | notebook | placement simulation duration, in minutes |
| `--calc-interval` | `5` | notebook | minutes between placement/LoS snapshots |
| `--n-ships` | `5` | notebook | number of ships |
| `--placement-budget-s` | `10` | notebook | placement search budget in seconds |
| `--uav-speed-kmh` | `130` | notebook | UAV cruise speed in km/h |
| `--uav-min-alt-m` | `1500` | notebook | minimum UAV altitude in metres |
| `--uav-max-alt-m` | `6100` | notebook | maximum UAV altitude in metres |
| `--dem-file` | unset | notebook | input DEM GeoTIFF path |
| `--export-dir` | `sim-out/exports/pipeline` | notebook/ns-3 | directory containing or receiving `nodes.csv` and `links.csv` |
| `--plot-dir` | `sim-out/plots` | notebook | placement/LoS plot output directory |
| `--skip-notebook` | false | pipeline | reuse an existing `--export-dir` instead of running placement generation |
| `--notebook-file` | `losGenerationBands.py` beside the runner | notebook | alternate placement-generator module |
| `--ns3-root` | required | ns-3 | path to the ns-3 checkout |
| `--cc-file` | unset | ns-3 | alternate ns-3 program file or multi-file source directory |
| `--out` | `sim-out/ns3/result` | ns-3 | output file prefix; relative paths are written under `sim-out/ns3` |
| `--compare` | false | ns-3 | run both UAV and ships-only configurations against the same export |

Any unrecognised `run_pipeline.py` argument is forwarded to the ns-3 program. This includes all of the flags in 4.2. Boolean ns-3 flags may be passed as bare `--flag` or as `--flag=0/1/true/false`.

### 4.2 All forwarded ns-3 parameters

The defaults below are the complete registry in `src/params.cc`; `--dir` and `--out` are normally supplied by `run_pipeline.py`, while `--useUav` is supplied automatically by `--compare`. The removed saturating-flow flags `--dataRateMbps` and `--lbandRateMbps` are rejected.

| parameter (flag) | default | purpose |
|---|---|---|
| `dir` | `sim-out/exports/direct` | scenario export directory |
| `out` | `result` | ns-3 output file prefix |
| `routing` | `olsr` | routing protocol: `olsr` or `aodv` |
| `useUav` | `1` | include UAV links and traffic destinations |
| `nUav` | `1` | number of final node indices treated as UAVs |
| `telemetryPeriodS` | `5` | telemetry round period in seconds |
| `telemetryBytes` | `128` | telemetry application payload size in bytes |
| `telemetryBurstPkts` | `1` | packets sent in each telemetry burst |
| `telemetryPktGapUs` | `10000` | packet gap within a telemetry train, in microseconds |
| `telemetryOrder` | `interleave` | `interleave` or `dest` packet scheduling |
| `telemetryQos` | `1` | enable EF ToS/QoS handling for telemetry |
| `dataPeriodMin` | `6` | Ku burst period in minutes |
| `dataBytes` | `500000` | offered Ku payload per ship burst, in bytes |
| `dataPktSize` | `1024` | Ku application packet size |
| `dataPktGapMs` | `5` | Ku packet gap, in milliseconds |
| `dataBurstRateMbps` | unset | optional pacing rate in Mbps; when unset, use `dataPktGapMs` |
| `burstSync` | `0` | must remain `0`; bursts are staggered |
| `burstJitterMs` | `10` | burst timing jitter in milliseconds |
| `lossAttribution` | `1` | enable packet-loss cause attribution |
| `drainS` | `2` | leave this much time for a burst/round to finish before simulation end |
| `warmup` | `30` | warm-up time in seconds |
| `stepS` | `300` | scenario snapshot step in seconds |
| `simTime` | `0` | simulation length; `0` uses the scenario length |
| `modeL` | `OfdmRate6Mbps` | L-band fixed/auto mode |
| `modeKu` | `OfdmRate6Mbps` | Ku-band fixed/auto mode |
| `stdL` | `80211a` | L-band Wi-Fi standard |
| `stdKu` | `80211a` | Ku-band Wi-Fi standard |
| `widthL` | `20` | L-band channel width in MHz |
| `widthKu` | `20` | Ku-band channel width in MHz |
| `rateAdapt` | `none` | rate adaptation: `none` or `ideal` |
| `rtscts` | `0` | enable RTS/CTS |
| `reqSnrDb` | `5` | legacy default required SNR in dB |
| `reqSnrLDb` | unset | optional L-band required-SNR override |
| `reqSnrKuDb` | unset | optional Ku-band required-SNR override |
| `freqL` | `1.5` | L-band centre frequency in GHz |
| `freqKu` | `16` | Ku-band centre frequency in GHz |
| `txL` | `30` | ship L-band TX power in watts |
| `txLUav` | `30` | UAV L-band TX power in watts |
| `txKu` | `50` | Ku-band TX power in watts |
| `gainL` | `3` | ship L-band antenna gain in dBi |
| `gainLUav` | `3` | UAV L-band antenna gain in dBi |
| `gainKuShip` | `30` | ship Ku-band antenna gain in dBi |
| `gainKuUav` | `25` | UAV Ku-band antenna gain in dBi |
| `nf` | `7` | receiver noise figure in dB |
| `noiseDensityDbmHz` | `-174` | thermal noise density in dBm/Hz |
| `rxMinDbm` | `-100` | received-signal objective threshold in dBm |
| `phyMinRssiDbm` | `-101` | PHY detection/CCA/preamble RSSI threshold in dBm |
| `fading` | `1` | enable per-packet Nakagami fading |
| `fadeKssDb` | `6` | Rician K-factor for ship-to-ship links in dB |
| `fadeKsuDb` | `10` | Rician K-factor for links touching a UAV in dB |
| `pointSigmaShipDeg` | `1` | ship pointing RMS error per axis in degrees |
| `pointSigmaUavDeg` | `1.5` | UAV pointing RMS error per axis in degrees |
| `pointTauS` | `20` | pointing-error correlation time in seconds |
| `pointCoeffDb` | `12` | pointing-loss coefficient in dB |
| `pointCapDb` | `30` | maximum pointing loss in dB |
| `beamK` | `27000` | beamwidth constant used to derive beamwidth from antenna gain |
| `seaState` | `3` | Douglas sea state, `0..9` |
| `seaTempC` | `20` | sea temperature in degrees C |
| `salinity` | `35` | sea salinity in ppt |
| `polV` | `1` | vertical polarisation; set `0` for horizontal |
| `asymFactor` | `20` | two-ray asymptotic phase-switch factor |
| `minSum` | `0.001` | two-ray magnitude clamp |
| `refreshS` | `5` | link-loss refresh interval in seconds |
| `rampS` | `20` | LoS appearance/disappearance fade duration in seconds |
| `pinDataKu` | `1` | pin Ku data traffic to the Ku interface |
| `rateOutageTarget` | `0.05` | maximum planner outage per link/attempt |
| `kuTargetMbps` | `33.33` | Ku throughput target used for planner verdicts |
| `lTargetMbps` | `5` | L throughput target used for planner verdicts |
| `arpQueue` | `3` | ARP pending-queue size |
| `assertRoutes` | `1` | fail routing-audit violations with exit code 3 |
| `printRoutes` | `0` | print routing tables to the routes output file |
| `run` | `1` | replication/run identifier |

### 4.3 Assumptions and placeholders

| parameter | default | status |
|---|---|---|
| L / Ku centre frequency (`freqL`, `freqKu`) | 1.5 / 16 GHz | scope |
| L tx power ship / UAV (`txL`, `txLUav`), Ku (`txKu`) | 30 W / 30 W, 50 W | scope for ship L and Ku; UAV L power **assumed equal** to ship; units are watts |
| antenna gain: L ship / UAV (`gainL`, `gainLUav`) | 3 / 3 dBi | **placeholder** |
| antenna gain: Ku ship / UAV (`gainKuShip`, `gainKuUav`) | 30 / 25 dBi | **placeholder** (the scope table says 30/30; the old code and flag list use 25 for the UAV) |
| receiver noise figure (`nf`), noise density | 7 dB, -174 dBm/Hz | scope |
| Rician K ship-ship / with UAV (`fadeKssDb`, `fadeKsuDb`) | 6 / 10 dB | **placeholder** |
| pointing RMS ship / UAV per axis (`pointSigmaShipDeg`, `pointSigmaUavDeg`), correlation (`pointTauS`) | 1 / 1.5 deg, 20 s | **placeholder** |
| pointing loss constants (`pointCoeffDb`, `pointCapDb`, `beamK`) | 12, 30 dB, 27000 | old code (now flags) |
| sea state, temperature, salinity, polarisation | 3, 20 C, 35 ppt, vertical | scope defaults |
| two-ray asymptotic switch and clamp (`asymFactor`, `minSum`) | 20, 0.001 | old code (now flags) |
| refresh / ramp (`refreshS`, `rampS`) | 5 s / 20 s | scope |
| Wi-Fi standard / width / mode | 802.11a, 20 MHz, OfdmRate6Mbps | existing defaults; any other standard defaults to MCS 7 |
| 40-160 MHz channels as a stand-in for L-band radios | used in tests | **open decision**: real L-band radios are normally much narrower |
| Ku channel plan | one shared channel | scope; validated with 5 ships only |
| required-SNR table | MCS 0..11 above | scope |
| `rxMinDbm` (received-signal objective) | -100 dBm | scope |
| `phyMinRssiDbm` | -101 dBm | added (see Wi-Fi above) |
| `rateOutageTarget` | 0.05 | added; ETX ~1.05 per hop, residual loss < 1e-9 after 7 MAC attempts |
| `arpQueue` | 3 | ns-3 default, exposed (first packets of a burst are lost while ARP resolves) |
| `telemetryQos` | on | EF ToS on telemetry packets and QoS enabled on the L radios |
| `telemetryOrder` | interleave | chosen from a measured comparison (see report) |
| propagation delay | 1 us fixed | deliberate; real delay is not modelled |

## 5. Routing design and failure modes (R1-R4)

* Addresses: L 10.1.1.0/24, Ku 10.1.2.0/24, node n = host n+1 on both. IPv4 interface indices are looked up from the devices.
* **Layout that works (`--pinDataKu=1`, OLSR):** list routing = OLSR (priority 10), static (0). OLSR ignores the Ku interface (`SetInterfaceExclusions`, legal after
  `Install` because OLSR reads it in `DoInitialize`), so it never learns, advertises or routes a Ku address. The static table keeps only the connected Ku subnet
  route, so a packet for a Ku address finds no OLSR entry and falls through to a direct route out of the Ku device. The connected L-subnet route is removed from
  the static table, so an L packet without an OLSR route is a clean "no route" instead of a blind one-hop attempt. Telemetry (L addresses) is relayed by OLSR over several hops.
* **Failure modes (all reproduced during development):**
  1. Unpinned OLSR on both interfaces routes Ku addresses over L-band next hops (the original bug; the audit reports it, exit code 3).
  2. Excluding Ku from OLSR with nothing else: Ku-subnet packets have no route (100% no-route).
  3. Static routing first: its connected L-subnet route intercepts L packets and kills multi-hop.
  4. AODV has no interface exclusion, so L destinations can be routed over Ku; AODV tables are on demand and private, so only the Ku-direct property is audited.
  5. ns-3's default PHY thresholds (-82 dBm) make weak links look dead; OLSR then loses neighbours (ship 0 was missing from 16-21 of 25 routes).
  6. Hidden terminals on the shared L channel raise per-link ETX above what outage alone explains (see the report).
* **Audit** (60 s into every step; `--printRoutes=1` dumps tables to `_routes.txt`; exit 3 on violations unless `--assertRoutes=0`): no route to a Ku address has an L next hop and OLSR carries no Ku
  destination; no L route uses Ku; every ship reaches every UAV Ku address directly out of its Ku device; every destination the L LoS graph connects has an OLSR route over LoS neighbours,
  and non-neighbours are reached over more than one hop.

## 6. Traffic and loss attribution

Two traffic types only (no saturating flows). Every payload starts with a 24-byte header inside the configured size.
* Ku data: every `--dataPeriodMin` each ship sends `--dataBytes` to the UAV's Ku address in `--dataPktSize` packets, paced at `--dataBurstRateMbps` (else `--dataPktGapMs`), ship s starting s/N of a period late.
  A burst is offered only if it finishes sending `--drainS` (2 s) before the end.
* L telemetry: every `--telemetryPeriodS` each ship sends `--telemetryBurstPkts` packets to every other node, one packet every `--telemetryPktGapUs`, round-robin across destinations (`--telemetryOrder`).
* `_drops.csv` causes: `no_route` (socket send failed), `ip_drop` (relay IP drops and ARP pending-queue overflow), `queue_drop`, `mac_retry_drop`, `phy_low_snr` / `phy_collision`
  (a retry-limit drop labelled by the dominant PHY failure type at the receiver while the frame waited: a heuristic), `ttl_expired`, `other`. The first cause of a packet wins; a packet that was
  dropped but also delivered (ACKs lost) is not counted as lost. `accounting_ok` = offered = delivered + causes within 0.1%.

## 7. Output files (prefix = `--out`)

`_linkbudget.csv`, `_plan.csv`, `_telemetry.csv`, `_datatransfer.csv`, `_lthroughput.csv` (the last two end with `min_burst_kbps,bursts`), `_latency.csv` (mean, p50, p95, p99, max per ship and class),
`_drops.csv`, `_phy.csv` (attempt-level PHY failures), `_steps.csv`, `_mac.csv`, `_linketx.csv`, `_etx.csv` (OLSR only), `_routes.txt` (with `--printRoutes=1`), `_meta.json` (command line, all parameters,
input hashes, ns-3 and program commit, seed/run, start time, wall clock). Column order of the pre-existing files is unchanged because `evaluate_objectives.py` and `run_replications.py` parse them.
The console summary keeps the old labels; the new lines come after them.

## 8. How to reproduce each acceptance test

Run from `deliv4/` with `NS3=<your ns-3-dev>`. Steps 2 and 3 need the program built (step 2 with `--sync` does that).

| test | command | what must hold |
|---|---|---|
| T1 input validation | `make test` | every T1_* case (malformed, truncated, mismatched files) plus the reference dataset hashes |
| T7 propagation | `make test` | 1214 golden rows within tolerance (`make golden` regenerates the table from `tests/golden/old_reference.cc`) |
| T5 routing assertion, T3 routing half | `python3 tests/run_routing_tests.py --ns3-root $NS3 --sync` | no Ku route with an L next hop; every LoS-reachable destination has a multi-hop route |
| T2, T3, T4, T6, T8, T10 (evaluate_objectives.py), T11 | `python3 tests/run_traffic_tests.py --ns3-root $NS3 --evaluate <path>/evaluate_objectives.py` | see `ACCEPTANCE_REPORT.md` |
| T10 runners | `python3 run_pipeline.py --ns3-root $NS3 --out with_uav --useUav=1`, then `python3 run_replications.py --ns3-root $NS3 --n 3 --out-prefix rep` (run next to your runner scripts, after `update_runners.py`) | not exercised by the author |
| T9 scale | not run: waived by the project owner | - |

T2/T3 use the re-baselined L-band mode (802.11ac, 20 MHz, VhtMcs0): at the originally specified 40 MHz VhtMcs3 the 44.6 km ship 0 - UAV link has negative margin.

## 9. How to run the complete pipeline

From the repository root (the directory containing `run_pipeline.py`), run the complete pipeline twice. The first run generates a new placement and uses the default traffic and radio settings. The second reuses that exact placement with the objective-load traffic and radio profile. Each run has its own output directory for simulation results, objective reports, and videos.

```sh
REPO="$HOME/ns-3-dev/angrybirds"
NS3="$HOME/ns-3-dev"
WORK="$REPO/sim-out/uavmesh-ideal"
DEFAULT_RUN="$WORK/default-run"
SATURATED_RUN="$WORK/saturated-run"
cd "$REPO"
source "$REPO/.vesselenv/bin/activate"
```

### 9.1 New placement, default traffic and radio profile

Do not pass `--skip-notebook`: the pipeline generates a new placement in `DEFAULT_RUN/export`. No traffic or radio flags are supplied, so ns-3 uses the defaults described in Sections 4 and 5.

```sh
python3 run_pipeline.py \
  --ns3-root "$NS3" \
  --export-dir "$DEFAULT_RUN/export" \
  --out "$DEFAULT_RUN/ns3/default"
```

Evaluate the run and create its network-link/signal-strength video:

```sh
python3 evaluate_objectives.py \
  --ns3-root "$DEFAULT_RUN/ns3" \
  --run "$DEFAULT_RUN/export:default:default" \
  --csv-out "$DEFAULT_RUN/per_ship_metrics.csv" \
  --md-out "$DEFAULT_RUN/objective_summary.md"

./.vesselenv/bin/python make-video/animate_network.py \
  --nodes "$DEFAULT_RUN/export/nodes.csv" \
  --linkbudget "$DEFAULT_RUN/ns3/default_linkbudget.csv" \
  --output "$DEFAULT_RUN/ns3/default_network_signal_strength.gif"
```

### 9.2 Reuse the placement, objective-load traffic and radio profile

This run deliberately skips placement generation and uses the export created in 9.1. Ku sends 10 MB bursts paced at 40 Mbps every three minutes; L sends interleaved trains of 60 2200-byte packets per destination at 3 ms gaps. The radio settings follow the Delivery 4 traffic tests (Ku 802.11ac/160 MHz/VhtMcs7, L 802.11ac/40 MHz/auto, ideal rate adaptation, RTS/CTS).

```sh
test -s "$DEFAULT_RUN/export/nodes.csv" && test -s "$DEFAULT_RUN/export/links.csv"

python3 run_pipeline.py \
  --ns3-root "$NS3" \
  --skip-notebook \
  --export-dir "$DEFAULT_RUN/export" \
  --out "$SATURATED_RUN/ns3/saturated" \
  --useUav=1 \
  --rateAdapt=ideal \
  --rateOutageTarget=0.12 \
  --stdL=80211ac \
  --widthL=40 \
  --modeL=auto \
  --stdKu=80211ac \
  --widthKu=160 \
  --modeKu=VhtMcs7 \
  --rtscts=1 \
  --simTime=3600 \
  --dataPeriodMin=3 \
  --dataBytes=10000000 \
  --dataPktSize=2200 \
  --dataBurstRateMbps=40 \
  --telemetryBytes=2200 \
  --telemetryBurstPkts=60 \
  --telemetryPktGapUs=3000 \
  --telemetryOrder=interleave
```

Evaluate that run and create its video:

```sh
python3 evaluate_objectives.py \
  --ns3-root "$SATURATED_RUN/ns3" \
  --run "$DEFAULT_RUN/export:saturated:saturated" \
  --ku-offered-mbps 40 \
  --l-offered-mbps 5.87 \
  --csv-out "$SATURATED_RUN/per_ship_metrics.csv" \
  --md-out "$SATURATED_RUN/objective_summary.md"

./.vesselenv/bin/python make-video/animate_network.py \
  --nodes "$DEFAULT_RUN/export/nodes.csv" \
  --linkbudget "$SATURATED_RUN/ns3/saturated_linkbudget.csv" \
  --output "$SATURATED_RUN/ns3/saturated_network_signal_strength.gif"
```

The first evaluator command intentionally does not specify offered traffic, so it infers load from the outputs and may report throughput as N/M when default traffic is below an objective threshold. The second supplies the offered rates so Ku and L throughput are measurable against the targets. The output prefixes produce `default_*.csv` and `saturated_*.csv`; each metadata file records the command line, parameters, and input hashes. The runner synchronizes the latest multi-file source under `uavmesh/deliv4/src` before building. The saturated-load run is not guaranteed to pass every objective: the acceptance report records ETX above 2.2 at objective L-band load, so inspect its per-ship report. 30-ship behavior is not validated.

## 10. Open decisions (scope section 14) and their state

| decision | state |
|---|---|
| ns-3 commit | `230ea2a3f300adb17d56cf17fe612c2646df668e` |
| single file vs multi-file | multi-file (`update_runners.py` handles the runners) |
| burst sizing / overlap | staggered bursts; objective runs use 10 MB Ku bursts paced at 40 Mbps and L trains paced at ~5.9 Mbps; Ku aggregate = sum of per-ship throughput |
| 40-160 MHz as L-band stand-in | used for tests; still open |
| Ku channel plan for 30 ships | open (one shared channel; only 5 ships validated) |
| real propagation delay | not modelled (no flag added) |
| real gains, UAV L power, K-factors, pointing sigmas | placeholders (section 4) |
| rate adaptation as default | no: `--rateAdapt=ideal` is an option; `--modeL/--modeKu=auto` plans a fixed mode from the scenario |

## 11. Known limits

* ETX objective: with objective L-band load (about 5.9 Mbps per ship) routes through the UAV measure 2.27-2.38 against the 2.2 limit; at low load the worst route is 1.996.
* Behaviour at 30 ships is not validated (T9 waived); the only data point is one 180 s run on a synthetic fully meshed scenario, where Ku passed and the shared L channel was overloaded.
* The planner's capacity numbers are estimates and ignore contention.
* `phy_low_snr` / `phy_collision` are heuristic labels; AODV has no L-route audit and no per-route ETX; data goes to the first UAV only; `--telemetryQos` was not A/B tested.
* The golden table for T7 is the old propagation math transcribed by hand from the old source (not extracted by script, not run inside ns-3).
