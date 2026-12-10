# deliv3 - traffic, measurement, loss attribution, ETX (complete)

Self-contained like the other folders (deliv2 modules + the new ones). `make test` runs the core tests (T1, T7, reference-dataset
hashes, T11 and T6 logic, planner, traffic schedule); the ns-3 acceptance tests are
`python3 tests/run_traffic_tests.py --ns3-root <ns-3-dev> [--evaluate <evaluate_objectives.py>]` (T2, T3, T4, T6, T8, T10, T11); T9 is `tests/run_scale_test.py` (slow)
and `tests/run_routing_tests.py` (T5, routing half of T3). `--sync` copies the sources into `<ns3>/scratch/uav_mesh_eval/`, configures and builds.

## What runs (stage 2, the ns-3 side)
* **Packets** (`src/traffic.*`): plain UDP sockets with our own sender and sink. Every payload starts with a 24-byte header (class,
  source, destination, burst id, sequence, send time) INSIDE the configured size, so `--dataPktSize=2200` is a 2200-byte payload.
  The band is chosen only by the destination address (Ku data -> the UAV's Ku address, direct; telemetry -> every other node's L address,
  OLSR multi-hop). Hop count comes from the IP TTL tag.
* **Ku bursts**: every `--dataPeriodMin`, `--dataBytes` in `--dataPktSize` packets, paced at `--dataBurstRateMbps` (else `--dataPktGapMs`).
  Ship s starts s/N of a period late (staggered; `--burstSync=1` is rejected). A burst is offered only if it finishes sending 2 s before simTime.
* **L telemetry**: every `--telemetryPeriodS`, a train of `--telemetryBurstPkts` packets per destination, one packet every
  `--telemetryPktGapUs`. `--telemetryOrder=interleave` (default) sends round-robin across destinations; `dest` sends one destination at a time.
  `--telemetryQos` (default on) marks telemetry EF (-> AC_VO) and enables QoS on the L radios, also for 802.11a.
* **Measurement** (`src/measurement.*`): burst throughput, PDR, latency percentiles, hops, loss attribution (below).
* **Outputs**: `_telemetry, _datatransfer, _lthroughput, _steps, _mac, _linketx, _etx, _linkbudget` (columns as before; `_datatransfer` and
  `_lthroughput` gain `min_burst_kbps,bursts`), plus `_latency, _drops, _phy, _plan, _meta.json`. Console summary keeps the old labels; new lines follow them.
* **Capacity check** at start-up: estimated channel capacity next to the aggregate pacing of the ships that overlap in the schedule.

## Loss attribution (`_drops.csv`)
Every packet is identified from its header. Causes: `no_route` (socket send failed at the source), `ip_drop` (IP-layer drops at relays, and
packets dropped while ARP resolves: ns-3 holds only 3 per neighbour, see `--arpQueue`), `queue_drop` (Wi-Fi queue full or expired),
`mac_retry_drop` (retry limit), `phy_low_snr` / `phy_collision` (a retry-limit drop labelled by the dominant PHY failure type seen at the
receiver while the frame waited/retried: a HEURISTIC, attempt-level counts are in `_phy.csv`), `ttl_expired`, `other`. The first cause of a
packet wins, and a packet that was dropped but also delivered (ACKs lost) is not counted as lost. `unaccounted = offered - delivered - causes`;
`accounting_ok` = within 0.1% (T6).

## Findings during this stage
* **Control mode.** With the control mode set to the data mode, ns-3 delivers NO unicast frame at all for 802.11ac at 20 MHz VhtMcs0 with
  RTS/CTS (VhtMcs1, 40 MHz and 802.11a are fine). For HT/VHT/HE the control frames (RTS/CTS/ACK) now use the highest legacy OFDM rate in
  {6, 12, 24} Mbps not above the data rate (the 802.11 control-response rule); 802.11a keeps "same as data". The planner's airtime uses the same rule.
* **ARP.** The first packets of a burst after an idle period are dropped while ARP resolves (about 0.7% of a 500 KB burst; far less for 10 MB).
  They are counted as `ip_drop`. `--arpQueue` (default 3 = ns-3 default) changes the pending-queue size.
* **Telemetry order.** Objective load on the reference dataset (same seed): interleave vs dest: PDR 99.968% vs 99.818%; worst telemetry delay
  108 ms vs 364 ms; worst-round L throughput of ship 0 5353 vs 1644 kbps; mean delay, p95, p99, ETX and MAC failures equal. Interleave is the default.
* **T9, 30 ships (synthetic fully meshed scenario, staggered bursts, 180 simulated s, objective Ku traffic + L trains of 10 packets).**
  Completed (exit 0) in 1001 s of wall clock on one core. **Ku verdict PASS**: sum of per-ship mean burst throughput 1198.6 Mbps (> 1000),
  all 30 ships above 33.33 Mbps, data accounting exact. **L-band verdict FAIL**: 0/30 ships above 5 Mbps, telemetry PDR 67.6%, mean delay 125 ms:
  ~6 ships overlap on one shared L channel and every telemetry packet is relayed, so the shared channel is overloaded (the start-up capacity
  estimate, which ignores contention, did not flag it). Telemetry accounting was 1.07% unaccounted in that overload (data: 0); the cause is NOT
  verified (my hypothesis: packets still queued at the end). After that run I added the "In flight at the end" line (MPDUs still in the MAC
  queues); two 5-ship overload cases account for every packet, but the 30-ship case was not repeated because the sandbox restarted mid-run.
  Re-run with `tests/run_scale_test.py` on your machine.
* **Performance.** 300 simulated seconds under 5-ship objective load take about 48 s of wall clock on one core (1500 s: 265 s; 30 ships: about 5.5 s of wall clock per simulated second). Packet simulation is ~98% of that: the
  loss-attribution traces (+/- noise), link refresh and ETX tracing are negligible (a routing-only run is 0.8 s); fading is ~12%.

## Rate planner and measurement core (plain C++, unit tested)
### Rate planner (`src/rate_planner.*`)
Runs before the simulation on the loaded scenario's link budget, so it follows the topology.
* Mode table per standard/width (802.11a/n/ac/ax, 1 stream): PHY rates from subcarriers x bits/symbol
  (VHT 20 MHz MCS0 = 6.5, 40 MHz MCS3 = 54, 160 MHz MCS7 = 585 Mbps ...), required SNR from the MCS table.
* For every link at every step: the highest mode whose per-attempt fading outage is <= `--rateOutageTarget`
  (default 0.05: ETX ~1.05 per hop, residual loss < 1e-9 after 7 MAC attempts).
* `--modeL=auto` / `--modeKu=auto`: the highest FIXED mode the weakest link in the scenario sustains; the
  report names that link. With `--rateAdapt=ideal` each link uses its own rate instead.
* Per-ship estimate of sustainable throughput vs the objectives (`--kuTargetMbps` 33.33, `--lTargetMbps` 5):
  one active sender, no aggregation, airtime = DIFS + mean backoff [+ RTS/CTS] + PHY header + MAC/LLC/IP/UDP +
  payload + SIFS + ACK. Ku: direct ship->UAV link. L: shortest-hop path to every node, all hops share the
  channel; destinations behind a link below the mode requirement lose their packets and are listed.
  These are ESTIMATES; the simulation is the verdict.

Reference dataset, objective traffic (Ku 160 MHz auto, 2200 B, 40 Mbps; L 2200 B every 3 ms):
| L-band configuration | result |
|---|---|
| 20 MHz VhtMcs0 fixed (auto) | every ship ~3-4 Mbps: UNLIKELY (PHY rate is 6.5 Mbps) |
| 40 MHz, rateAdapt=ideal, outage target 0.05 | ship 0's 44.6 km link (7.7 dB) is below target even at MCS0: ship 0 unusable, others 4.7 Mbps (lose ship 0 as a destination) |
| 40 MHz, rateAdapt=ideal, `--rateOutageTarget=0.12` | all five ships ok |
| 20 MHz, rateAdapt=ideal | ships 1-4 ok, ship 0 4.67 Mbps UNLIKELY |
Ku is fine in every case (~52.8 Mbps estimated per ship against 33.33).

### Choosing `--rateOutageTarget`: `<out>_plan.csv` and the sweep
* `<out>_plan.csv` (long format, one row per link x step x mode): `step,band,i,j,snr_db,mode,rate_mbps,req_snr_db,outage_prob,usable,selected`.
  `outage_prob` is that link's per-attempt fading outage at that mode; `usable` = outage <= the current target; `selected` marks the
  mode the planner picks. The row for a band's LOWEST mode gives the smallest target at which that link works at all.
  (`_linkbudget.csv`'s `outage_prob` is only for your one configured mode.)
* Console: the smallest target at which every link of a band is usable at its lowest mode (and which link sets it), and a sweep over
  0.001 ... 0.5 showing, per target, which ships are ok on Ku and L, the smallest target with every ship ok, and the current one.
  Reference dataset, L 40 MHz adaptive: ship 0's 0-5 link needs 0.1152, so `--rateOutageTarget=0.116` or above makes all five ships ok.
  A higher target means more per-attempt loss (ETX per hop ~ 1/(1 - target)).

### Measurement core (`src/measurement.*`)
* Time in integer ns; per (class, ship, burst) bookkeeping; duplicates ignored and counted.
* Burst throughput = delivered payload bytes / (last packet received - first packet SENT), so a lost first
  packet still starts the clock. Per ship: mean and minimum over its bursts; a burst that delivered nothing counts as 0.
  L-band: the same over each telemetry round, all destinations together, a relayed packet counted once.
* Offered packets come from the settings (bursts/rounds scheduled x packets), so packets that never reach the wire are lost.
* Loss attribution: `no_route, ip_drop, queue_drop, mac_retry_drop, phy_low_snr, phy_collision, ttl_expired, other`;
  `unaccounted = offered - delivered - causes`; flagged when above 0.1% of offered (T6).
* Latency: mean, p50, p95, p99, max (log-bucket histogram, 0.5% resolution) per ship and class, plus an `all` row.
* Writers (columns exactly as the scope): `_datatransfer.csv`, `_lthroughput.csv` (+ `min_burst_kbps,bursts`),
  `_telemetry.csv`, `_latency.csv`, `_drops.csv`. Same input -> byte-identical files.

## Decisions recorded
* Throughput counts UDP payload bytes (the old tool counted IP bytes: 28 B more per packet).
* Ku aggregate = sum of the per-ship `throughput_kbps`, whether or not bursts overlap (what evaluate_objectives.py does);
  no separate aggregate file.
* Bursts are staggered; `--burstSync=1` is rejected with a clear message; `--burstJitterMs` is accepted but unused.
* New flags: `rateOutageTarget`, `kuTargetMbps`, `lTargetMbps`, `telemetryOrder` (dest | interleave; implemented in stage 2).


## Known limits and open items
* ETX objective (route ETX < 2.2): with objective L traffic (5.9 Mbps per ship) routes through the UAV measure 2.27-2.38 (both telemetry orders);
  at low load the worst route is 1.996. Per-link ETX is 1.18-1.33 under load, more than ship 0's 11% outage explains (collisions and hidden
  terminals). `--rateOutageTarget=0.12` (needed for ship 0 at 40 MHz) and ETX < 2.2 are in tension.
* Packets lost at PHY are retried by the MAC, so `phy_low_snr` / `phy_collision` are a heuristic label on retry-limit drops (see above).
* The planner's capacity estimate ignores contention; it is optimistic for many overlapping senders (T9).
* Multi-UAV traffic: data goes to the first UAV only. AODV: no L-route audit yet (tables are on demand) and its per-route ETX is not traced.
* `--telemetryQos` is implemented and enabled, but its effect was not isolated in an A/B run.
