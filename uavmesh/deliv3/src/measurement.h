// Measurement core (independent of ns-3): per-ship / per-burst accounting of offered, sent, delivered and
// lost packets, burst throughput, latency distributions and drop causes. Time is integer nanoseconds so
// results are deterministic. The ns-3 traffic apps and trace hooks only call into this class.
#pragma once
#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace uavmesh {

enum class Cls { Telemetry = 0, Data = 1 };  // telemetry = L band, data = Ku band
enum class Drop { NoRoute = 0, IpDrop, QueueDrop, MacRetry, PhyLowSnr, PhyCollision, Ttl, Other, kCount };
constexpr int kDropCount = static_cast<int>(Drop::kCount);
const char* dropName(Drop d);
const char* clsName(Cls c);

// Log-bucketed histogram (0.5% relative resolution) so percentiles cost O(buckets), not O(samples).
class LatencyHist {
 public:
  void Add(int64_t ns);
  void Merge(const LatencyHist& o);
  uint64_t Count() const { return count_; }
  double MeanMs() const { return count_ ? sumNs_ / 1e6 / count_ : 0.0; }
  double MaxMs() const { return count_ ? maxNs_ / 1e6 : 0.0; }
  double PercentileMs(double p) const;  // nearest rank; p in (0, 100]
 private:
  std::map<int, uint64_t> buckets_;  // ordered: deterministic
  uint64_t count_ = 0;
  double sumNs_ = 0;
  int64_t minNs_ = INT64_MAX, maxNs_ = 0;
};

struct FlowRow {  // one row of _datatransfer.csv / _lthroughput.csv / _telemetry.csv
  int ship = 0;
  uint64_t offered = 0, sent = 0, noRoute = 0, rx = 0, duplicates = 0;
  double pdr = 0, meanDelayMs = 0, meanHops = 0;
  double throughputKbps = 0;  // mean burst throughput
  double minBurstKbps = 0;
  int bursts = 0;
  uint64_t dropByCause[kDropCount] = {};
  int64_t unaccounted = 0;    // offered - rx - sum(drops); negative = more accounted than offered
};

class Collector {
 public:
  explicit Collector(int nShips);

  // A burst (Ku) or round (L) was scheduled: `packets` packets are offered, whether or not they reach the wire.
  void Offer(Cls c, int src, int burst, uint64_t packets);
  // The packet was handed to the socket successfully.
  void Sent(Cls c, int src, int burst, uint32_t bytes, int64_t tNs);
  void Dropped(Cls c, int src, Drop cause, uint64_t n = 1);
  // Identity-based drop: the first recorded cause of a packet wins, and a packet that is ALSO delivered (e.g. the MAC gave up
  // after losing the ACK, but the data arrived) is not counted as lost.
  void DroppedPacket(Cls c, int src, int dst, int burst, uint32_t seq, Drop cause);
  // Final-destination reception. Returns false (and counts a duplicate) if (src,dst,burst,seq) was already received.
  bool Received(Cls c, int src, int dst, int burst, uint32_t seq, uint32_t bytes, int hops, int64_t tSendNs,
                int64_t tRecvNs);

  FlowRow Row(Cls c, int ship) const;
  // Burst throughput (kbps) of every offered burst of this ship, in burst order; 0 for a burst that delivered nothing.
  std::vector<double> BurstKbps(Cls c, int ship) const;
  // Sequence numbers in [0, n) of (src,dst,burst) that were never received (debugging / loss forensics).
  std::vector<uint32_t> MissingSeqs(Cls c, int src, int dst, int burst, uint32_t n) const;
  FlowRow Total(Cls c) const;  // all ships of a class (delay/hops weighted by receptions)
  const LatencyHist& Latency(Cls c, int ship) const;
  LatencyHist LatencyAll(Cls c) const;

  // Output files (column order is parsed by evaluate_objectives.py / run_replications.py; do not change).
  void WriteTelemetryCsv(const std::string& path) const;       // ship,possible_receptions,sent_pkts,...
  void WriteFlowCsv(const std::string& path, Cls c) const;      // datatransfer (Data) / lthroughput (Telemetry)
  void WriteLatencyCsv(const std::string& path) const;
  void WriteDropsCsv(const std::string& path, double tolerance = 0.001) const;
  // True when every flow satisfies offered = delivered + causes within `tolerance` (T6).
  bool LossAccountingOk(double tolerance = 0.001) const;

 private:
  struct Burst {
    uint64_t offered = 0, sent = 0, rxPkts = 0, rxBytes = 0;
    int64_t firstTx = INT64_MAX, lastRx = -1;
  };
  struct Flow {
    std::map<int, Burst> bursts;
    uint64_t offered = 0, sent = 0, rx = 0, duplicates = 0;
    double hopSum = 0;
    uint64_t drops[kDropCount] = {};
    LatencyHist lat;
  };
  Flow& F(Cls c, int src) { return flows_[static_cast<int>(c)].at(src); }
  const Flow& F(Cls c, int src) const { return flows_[static_cast<int>(c)].at(src); }
  int nShips_;
  std::vector<Flow> flows_[2];
  std::map<std::tuple<int, int, int, int>, std::vector<bool>> seen_;  // (cls,src,dst,burst) -> received seqs
  std::map<std::tuple<int, int, int, int, uint32_t>, Drop> dropEvents_;  // (cls,src,dst,burst,seq) -> first cause
  bool Delivered(int c, int src, int dst, int burst, uint32_t seq) const;
};

}  // namespace uavmesh
