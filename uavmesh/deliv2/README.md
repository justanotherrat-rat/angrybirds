# deliv2 - Wi-Fi/channel setup, routing, route audit (T3 routing half, T5)

Built and tested against ns-3-dev commit `230ea2a3f300adb17d56cf17fe612c2646df668e` (Linux, optimized
profile, modules wifi/olsr/aodv/flow-monitor/applications/mobility/propagation/internet/network/core).
Zero compiler warnings in that build (`NS3_WARNINGS_AS_ERRORS` was OFF; not yet tried with -Werror).

## Build and run
    # place the uavmesh/ folder next to run_pipeline.py, then once:
    python3 uavmesh/deliv2/tools/update_runners.py run_pipeline.py run_replications.py
    # the runners then sync the NEWEST uavmesh/deliv<N>/src/*.{cc,h} (that contains
    # uav_mesh_eval_main.cc) into <ns3>/scratch/uav_mesh_eval/ and build/run it.
    # by hand:  ./ns3 configure   (once, after the files are copied)
    #           ./ns3 build uav_mesh_eval_main
    #           ./ns3 run "uav_mesh_eval_main --dir=<export dir> --out=<prefix> [flags]"
    # routing tests; --sync copies the sources into <ns3>/scratch, configures and builds first:
    python3 uavmesh/deliv2/tests/run_routing_tests.py --ns3-root ~/ns-3-dev --sync
    # without --sync it only checks that the program is synced/built and says what is missing
In a multi-file scratch directory ns-3 names the target after the file containing main(), so the
run name is `uav_mesh_eval_main` (or `scratch/uav_mesh_eval/uav_mesh_eval_main`), not `scratch/uav_mesh_eval`.

## Modules (src/)
| file | role |
|---|---|
| `network_builder.*` | nodes, waypoint mobility, two independent Yans channels (L, Ku) each with a MatrixPropagationLossModel + optional fading, per-band PHYs/MACs (standard, width, mode, RTS/CTS, rateAdapt none/ideal) |
| `fading_model.*` | per-packet unit-mean Nakagami-m power fading, chained after the matrix loss |
| `link_dynamics.*` | every refreshS: loss from live positions (two-ray) + Ku pointing loss (Gauss-Markov), links fade in/out over rampS; fixed RNG streams |
| `routing_setup.*` | internet stack, addressing, routing layout, `RoutingAudit` |
| `uav_mesh_eval_main.cc` | scenario -> link budget -> network -> routing -> audit (traffic arrives in deliverable 3) |

## Routing design (R1-R4) and why it works
* **Addresses**: L 10.1.1.0/24, Ku 10.1.2.0/24, node n = host n+1. IPv4 interface indices are looked up
  from the devices (the old code assumed index 2 for Ku).
* **pinDataKu=1 (default), OLSR**: list routing = OLSR (priority 10) then static (0). OLSR is told to
  ignore the Ku interface (`SetInterfaceExclusions`, legal after Install because OLSR reads it in
  DoInitialize), so it never learns, advertises or routes a Ku address. The static table keeps only the
  connected Ku subnet route, so a packet for a Ku address finds no OLSR entry and falls through to a
  direct route out of the Ku device. The connected L-subnet route is REMOVED from the static table, so
  an L packet with no OLSR route is a clean "no route" instead of a blind one-hop attempt.
* **Why the earlier attempts failed**: ExcludeInterface alone left nothing to route Ku-subnet packets
  (100% no-route); static-first intercepted L-subnet packets with the connected route, killing
  multi-hop. Here static only ever matches the Ku subnet, and OLSR owns the L subnet.
* **AODV** (`--routing=aodv`): static first (Ku only), AODV second. AODV has no interface exclusion, so
  an L destination could be routed over Ku; AODV tables are on-demand and private, so the audit checks
  only the Ku-direct property for now and says so. Auditing AODV needs traffic: deliverable 3.
* **pinDataKu=0** (legacy): protocol on both interfaces. The audit reproduces the original bug: OLSR
  routes Ku addresses via L-band next hops (negative control in the tests).
* **Audit** (60 s into every step; `--printRoutes=1` dumps tables to `<out>_routes.txt`; exit code 3
  on violations unless `--assertRoutes=0`): (a) no route to a Ku address has an L next hop and, with
  the pin, OLSR carries no Ku destination at all; (b) no route to an L address uses Ku; (c) every ship ->
  UAV Ku address resolves directly out of the ship's Ku device; (d) every destination the L-band LoS
  graph connects has an OLSR route whose next hop is an L-band LoS neighbour, and destinations that are
  not direct neighbours are reached over more than one hop.

## PHY thresholds (a finding)
ns-3 defaults (preamble-detection MinimumRssi -82 dBm, CcaSensitivity -82 dBm) rejected the ship 0 - UAV
link (-83.3 dBm) although the received-signal objective is -100 dBm: OLSR lost ship 0 (16-21 of 25 routes).
`--phyMinRssiDbm` (default -101) sets RxSensitivity, CcaSensitivity and the preamble MinimumRssi together.
After it: 25/25 routes, 14 multi-hop (graph expects 14), mean hops 1.56 on all 12 steps.

## Results on the reference dataset (this build)
Full 3600 s run, all 12 steps audited: OK (about 1.2 s wall clock). Unpinned OLSR: fails as intended.
Re-baselined T2 radios (ac; Ku 160 MHz VhtMcs7; L 20 MHz VhtMcs0; RTS/CTS): no negative-margin link,
audit OK. Same seed -> identical route dumps and link budget.

## Decisions recorded
* T2/T3 re-baselined to a lower L-band mode: L 20 MHz VhtMcs0 (5 dB needed; worst link ship 0 - UAV has
  +5.7 dB mean margin). Ku 160 MHz VhtMcs7 unchanged. The PDR/delay thresholds are applied in D3.

## Not done yet
AODV L-route audit; ETX/MAC traces; traffic and all measurement outputs (deliverable 3); `_meta.json`;
real propagation-delay flag; multi-UAV exercise (code paths exist, untested).

## Relation to deliv1
`src/` is self-contained: it holds the deliverable 1 modules (loader, propagation, link budget) and the
new ns-3 modules. The only deliverable 1 files that changed are `params.h/.cc` (new flags
`phyMinRssiDbm`, `assertRoutes`, and `NetworkOptions`). `make test` here still runs the 29 core tests
(T1, T7, reference-dataset hashes); the ns-3 routing tests are `tests/run_routing_tests.py`.
Reference dataset copy: `tests/data/reference` (hashes in `SHA256SUMS`).
