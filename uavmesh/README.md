# uavmesh - ns-3 ship/UAV mesh evaluator rewrite

One folder per deliverable; each is self-contained and builds on its own.

| folder | content | how to check |
|---|---|---|
| `deliv1/` | input loader, propagation model, link-budget report | `cd deliv1 && make test` (29 tests: T1, T7) |
| `deliv2/` | deliv1 modules + ns-3 radios/channels, routing layout, route audit, runner patch script | `cd deliv2 && make test`, then `python3 tests/run_routing_tests.py --ns3-root <ns-3-dev> --sync` |
| `deliv3/` | deliv2 + rate planner, UDP traffic (Ku bursts, L telemetry), measurement, loss attribution, ETX, all output files | `cd deliv3 && make test` (52 tests), then `python3 tests/run_routing_tests.py --ns3-root <ns-3-dev> --sync` and `python3 tests/run_traffic_tests.py --ns3-root <ns-3-dev> --evaluate <evaluate_objectives.py>`; scale test: `tests/run_scale_test.py` |
| `deliv4/` | deliv3 sources unchanged + handover README (model equations, assumptions/placeholders, routing design, how to reproduce each test) + `ACCEPTANCE_REPORT.md`; T9 waived | `cd deliv4 && make test`; the ns-3 scripts are the same as deliv3 (`run_routing_tests.py --sync`, `run_traffic_tests.py`) |

Target ns-3: ns-3-dev commit 230ea2a3f300adb17d56cf17fe612c2646df668e. Each folder has its own README.
