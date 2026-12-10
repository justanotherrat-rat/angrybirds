// Pure schedule logic for the two traffic types (no ns-3): which bursts/rounds exist, when each packet is
// sent, and how many packets are OFFERED. The ns-3 traffic manager only executes this plan.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "params.h"

namespace uavmesh {

struct DataBurst {  // Ku: ship -> first UAV
  int ship = 0, burst = 0;
  double startS = 0;
  uint64_t packets = 0;
  double gapS = 0;
  double lastSendS() const { return startS + double(packets - 1) * gapS; }
};
struct TelemetryRound {  // L: ship -> every other node
  int ship = 0, round = 0;
  double startS = 0;
  uint64_t packets = 0;  // (nNodes - 1) * telemetryBurstPkts
  double gapS = 0;
  double lastSendS() const { return startS + double(packets - 1) * gapS; }
};
struct TelemetrySend {
  int dst = 0;
  uint32_t seq = 0;  // index among that destination's packets in the round
};

double dataGapSeconds(const TrafficOptions& t);  // dataBurstRateMbps if set, else dataPktGapMs
uint64_t dataPacketsPerBurst(const TrafficOptions& t);  // max(1, dataBytes / dataPktSize)

// Ship s starts s/N of a period late (bursts are staggered). A burst/round is only included if its last
// packet is sent at least drainS before simTime, so the offered count never contains packets that could not finish.
std::vector<DataBurst> planDataBursts(const TrafficOptions& t, int nShips, double simTimeS);
std::vector<TelemetryRound> planTelemetryRounds(const TrafficOptions& t, int nShips, int nNodes, double simTimeS);

// Order in which a round's packets are sent. "dest": all packets to destination 1, then destination 2, ...
// "interleave": packet 0 to every destination, then packet 1 to every destination, ...
std::vector<TelemetrySend> telemetrySendOrder(int nNodes, int ship, int burstPkts, const std::string& order);

// Most intervals [start, end] that overlap at any instant.
int maxConcurrent(std::vector<std::pair<double, double>> intervals);

}  // namespace uavmesh
