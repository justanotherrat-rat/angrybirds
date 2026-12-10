// Run-level outputs that are not per-packet statistics: _steps.csv, _meta.json, the console summary and
// the start-up capacity check. Independent of ns-3.
#pragma once
#include <iosfwd>
#include <string>
#include <utility>
#include <vector>

#include "measurement.h"
#include "params.h"
#include "rate_planner.h"
#include "scenario.h"
#include "traffic_plan.h"

namespace uavmesh {

// step,t_start_s,links_L,links_Ku,telemetry_tx_pkts,telemetry_rx_receptions,telemetry_pdr (columns parsed by other tools).
void WriteStepsCsv(const std::string& path, const Scenario& sc, const ModelParams& mp, const TrafficOptions& to,
                   const std::vector<uint64_t>& stepTx, const std::vector<uint64_t>& stepRx, double simTimeS);

struct RunInfo {
  std::vector<std::string> args;                                  // full command line
  std::vector<std::pair<std::string, std::string>> parameters;    // every flag after defaults
  double simTimeS = 0, wallClockS = 0;
  std::string startUtc, ns3Commit, programCommit;
  int run = 1;
};
std::string IsoUtcNow();
std::string GitCommit(const std::string& dir);  // "unknown" if not a git checkout
void WriteMetaJson(const std::string& path, const Scenario& sc, const RunInfo& info);

struct MacSummary {
  uint64_t failL = 0, failKu = 0, dropL = 0, dropKu = 0;
  uint64_t queuedAtEnd = 0;  // MPDUs still in the MAC queues when the simulation stopped
  bool traceOk = true;
};
// The block the runner scripts and people read: labels are kept exactly as in the old program. Extra lines
// (loss attribution, burst throughput) come AFTER the old ones.
void PrintSummary(std::ostream& os, const ModelParams& mp, const NetworkOptions& opt, const Collector& col,
                  const MacSummary& mac, uint64_t dataSendFailures, const std::string& out, const Scenario& sc, bool etxFiles,
                  bool phyFile);

struct CapacityInput {
  const BandPlan *ku = nullptr, *l = nullptr;
  bool adaptive = false;
  int kuOverlap = 0, lOverlap = 0;  // most ships transmitting at the same instant (from the schedule)
  double kuPaceMbps = 0, lPaceMbps = 0;  // per-ship pacing
  double meanHopsL = 1.0;
};
void PrintCapacityCheck(std::ostream& os, const ModelParams& mp, const TrafficOptions& to, bool rtscts, const CapacityInput& in);

}  // namespace uavmesh
