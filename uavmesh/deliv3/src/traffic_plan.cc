#include "traffic_plan.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace uavmesh {

double dataGapSeconds(const TrafficOptions& t) {
  if (t.dataBurstRateMbps > 0) return t.dataPktSize * 8.0 / (t.dataBurstRateMbps * 1e6);
  return t.dataPktGapMs / 1000.0;
}

uint64_t dataPacketsPerBurst(const TrafficOptions& t) {
  return std::max<uint64_t>(1, static_cast<uint64_t>(t.dataBytes / t.dataPktSize));
}

std::vector<DataBurst> planDataBursts(const TrafficOptions& t, int nShips, double simTimeS) {
  std::vector<DataBurst> out;
  const double period = t.dataPeriodMin * 60.0, gap = dataGapSeconds(t);
  const uint64_t pk = dataPacketsPerBurst(t);
  for (int s = 0; s < nShips; ++s)
    for (int b = 0;; ++b) {
      DataBurst d{s, b, t.warmup + s * period / nShips + b * period, pk, gap};
      if (d.lastSendS() + t.drainS > simTimeS) break;
      out.push_back(d);
    }
  return out;
}

std::vector<TelemetryRound> planTelemetryRounds(const TrafficOptions& t, int nShips, int nNodes, double simTimeS) {
  std::vector<TelemetryRound> out;
  const double gap = t.telemetryPktGapUs / 1e6;
  const uint64_t pk = static_cast<uint64_t>(nNodes - 1) * static_cast<uint64_t>(t.telemetryBurstPkts);
  for (int s = 0; s < nShips; ++s)
    for (int r = 0;; ++r) {
      TelemetryRound d{s, r, t.warmup + s * t.telemetryPeriodS / nShips + r * t.telemetryPeriodS, pk, gap};
      if (d.lastSendS() + t.drainS > simTimeS) break;
      out.push_back(d);
    }
  return out;
}

std::vector<TelemetrySend> telemetrySendOrder(int nNodes, int ship, int burstPkts, const std::string& order) {
  std::vector<int> dests;
  for (int d = 0; d < nNodes; ++d)
    if (d != ship) dests.push_back(d);
  std::vector<TelemetrySend> out;
  if (order == "dest") {
    for (int d : dests)
      for (int k = 0; k < burstPkts; ++k) out.push_back({d, static_cast<uint32_t>(k)});
  } else if (order == "interleave") {
    for (int k = 0; k < burstPkts; ++k)
      for (int d : dests) out.push_back({d, static_cast<uint32_t>(k)});
  } else {
    throw std::invalid_argument("telemetryOrder must be dest or interleave");
  }
  return out;
}

int maxConcurrent(std::vector<std::pair<double, double>> iv) {
  std::vector<std::pair<double, int>> ev;  // (time, +1 start / -1 end); ends sort before starts at equal time
  for (auto& p : iv) { ev.push_back({p.first, +1}); ev.push_back({p.second, -1}); }
  std::sort(ev.begin(), ev.end(), [](auto& a, auto& b) { return a.first != b.first ? a.first < b.first : a.second < b.second; });
  int cur = 0, best = 0;
  for (auto& e : ev) { cur += e.second; best = std::max(best, cur); }
  return best;
}

}  // namespace uavmesh
