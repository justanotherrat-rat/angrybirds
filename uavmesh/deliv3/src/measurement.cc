#include "measurement.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace uavmesh {

const char* dropName(Drop d) {
  static const char* n[] = {"no_route", "ip_drop", "queue_drop", "mac_retry_drop", "phy_low_snr", "phy_collision",
                            "ttl_expired", "other"};
  return n[static_cast<int>(d)];
}
const char* clsName(Cls c) { return c == Cls::Telemetry ? "telemetry" : "data"; }

// ---------------------------------------------------------------------------------- histogram
namespace {
constexpr double kBase = 1.005;
int bucketOf(int64_t ns) { return ns < 1 ? -1 : static_cast<int>(std::floor(std::log(double(ns)) / std::log(kBase))); }
double bucketNs(int b) { return b < 0 ? 0.0 : std::pow(kBase, b + 0.5); }
}  // namespace

void LatencyHist::Add(int64_t ns) {
  if (ns < 0) ns = 0;
  ++buckets_[bucketOf(ns)];
  ++count_;
  sumNs_ += double(ns);
  minNs_ = std::min(minNs_, ns);
  maxNs_ = std::max(maxNs_, ns);
}

void LatencyHist::Merge(const LatencyHist& o) {
  for (const auto& kv : o.buckets_) buckets_[kv.first] += kv.second;
  count_ += o.count_;
  sumNs_ += o.sumNs_;
  minNs_ = std::min(minNs_, o.minNs_);
  maxNs_ = std::max(maxNs_, o.maxNs_);
}

double LatencyHist::PercentileMs(double p) const {
  if (!count_) return 0.0;
  const uint64_t rank = static_cast<uint64_t>(std::ceil(p / 100.0 * double(count_)));
  uint64_t acc = 0;
  for (const auto& kv : buckets_) {
    acc += kv.second;
    if (acc >= std::max<uint64_t>(rank, 1)) {
      const double v = std::min(std::max(bucketNs(kv.first), double(minNs_)), double(maxNs_));
      return v / 1e6;
    }
  }
  return maxNs_ / 1e6;
}

// ---------------------------------------------------------------------------------- collector
Collector::Collector(int nShips) : nShips_(nShips) {
  for (auto& v : flows_) v.assign(nShips, Flow{});
}

void Collector::Offer(Cls c, int src, int burst, uint64_t packets) {
  Flow& f = F(c, src);
  f.bursts[burst].offered += packets;
  f.offered += packets;
}

void Collector::Sent(Cls c, int src, int burst, uint32_t /*bytes*/, int64_t tNs) {
  Flow& f = F(c, src);
  Burst& b = f.bursts[burst];
  ++b.sent;
  ++f.sent;
  b.firstTx = std::min(b.firstTx, tNs);
}

void Collector::Dropped(Cls c, int src, Drop cause, uint64_t n) { F(c, src).drops[static_cast<int>(cause)] += n; }

void Collector::DroppedPacket(Cls c, int src, int dst, int burst, uint32_t seq, Drop cause) {
  dropEvents_.emplace(std::make_tuple(static_cast<int>(c), src, dst, burst, seq), cause);
}

bool Collector::Delivered(int c, int src, int dst, int burst, uint32_t seq) const {
  auto it = seen_.find({c, src, dst, burst});
  return it != seen_.end() && seq < it->second.size() && it->second[seq];
}

bool Collector::Received(Cls c, int src, int dst, int burst, uint32_t seq, uint32_t bytes, int hops,
                         int64_t tSendNs, int64_t tRecvNs) {
  Flow& f = F(c, src);
  std::vector<bool>& s = seen_[{static_cast<int>(c), src, dst, burst}];
  if (s.size() <= seq) s.resize(size_t(seq) + 1, false);
  if (s[seq]) {
    ++f.duplicates;
    return false;
  }
  s[seq] = true;
  Burst& b = f.bursts[burst];
  ++b.rxPkts;
  b.rxBytes += bytes;
  b.lastRx = std::max(b.lastRx, tRecvNs);
  ++f.rx;
  f.hopSum += hops;
  f.lat.Add(tRecvNs - tSendNs);
  return true;
}

std::vector<double> Collector::BurstKbps(Cls c, int ship) const {
  std::vector<double> out;
  for (const auto& kv : F(c, ship).bursts) {
    const Burst& b = kv.second;
    if (b.offered == 0 && b.sent == 0) continue;  // not an offered burst
    if (b.rxPkts == 0 || b.firstTx == INT64_MAX || b.lastRx <= b.firstTx) { out.push_back(0.0); continue; }
    // delivered payload bytes / (last packet received - first packet sent)
    out.push_back(double(b.rxBytes) * 8.0 / (double(b.lastRx - b.firstTx) / 1e9) / 1000.0);
  }
  return out;
}

FlowRow Collector::Row(Cls c, int ship) const {
  const Flow& f = F(c, ship);
  FlowRow r;
  r.ship = ship;
  r.offered = f.offered; r.sent = f.sent; r.rx = f.rx; r.duplicates = f.duplicates;
  r.pdr = f.offered ? double(f.rx) / double(f.offered) : 0.0;
  r.meanDelayMs = f.lat.MeanMs();
  r.meanHops = f.rx ? f.hopSum / double(f.rx) : 0.0;
  const std::vector<double> k = BurstKbps(c, ship);
  r.bursts = static_cast<int>(k.size());
  if (!k.empty()) {
    double sum = 0;
    for (double v : k) sum += v;
    r.throughputKbps = sum / double(k.size());
    r.minBurstKbps = *std::min_element(k.begin(), k.end());
  }
  int64_t causes = 0;
  for (int d = 0; d < kDropCount; ++d) r.dropByCause[d] = f.drops[d];
  const int ci = static_cast<int>(c);
  for (auto it = dropEvents_.lower_bound({ci, ship, INT32_MIN, INT32_MIN, 0});
       it != dropEvents_.end() && std::get<0>(it->first) == ci && std::get<1>(it->first) == ship; ++it) {
    const auto& key = it->first;
    if (Delivered(ci, ship, std::get<2>(key), std::get<3>(key), std::get<4>(key))) continue;  // not actually lost
    ++r.dropByCause[static_cast<int>(it->second)];
  }
  for (int d = 0; d < kDropCount; ++d) causes += int64_t(r.dropByCause[d]);
  r.noRoute = r.dropByCause[static_cast<int>(Drop::NoRoute)];
  r.unaccounted = int64_t(f.offered) - int64_t(f.rx) - causes;
  return r;
}

std::vector<uint32_t> Collector::MissingSeqs(Cls c, int src, int dst, int burst, uint32_t n) const {
  std::vector<uint32_t> out;
  for (uint32_t k = 0; k < n; ++k)
    if (!Delivered(static_cast<int>(c), src, dst, burst, k)) out.push_back(k);
  return out;
}

FlowRow Collector::Total(Cls c) const {
  FlowRow t;
  double hops = 0;
  for (int s = 0; s < nShips_; ++s) {
    const FlowRow r = Row(c, s);
    t.offered += r.offered; t.sent += r.sent; t.rx += r.rx; t.duplicates += r.duplicates; t.noRoute += r.noRoute;
    for (int d = 0; d < kDropCount; ++d) t.dropByCause[d] += r.dropByCause[d];
    t.unaccounted += r.unaccounted;
    t.throughputKbps += r.throughputKbps;  // sum of per-ship mean burst throughput (Ku aggregate definition)
    t.bursts += r.bursts;
    hops += F(c, s).hopSum;
  }
  t.pdr = t.offered ? double(t.rx) / double(t.offered) : 0.0;
  const LatencyHist all = LatencyAll(c);
  t.meanDelayMs = all.MeanMs();
  t.meanHops = t.rx ? hops / double(t.rx) : 0.0;
  return t;
}

const LatencyHist& Collector::Latency(Cls c, int ship) const { return F(c, ship).lat; }

LatencyHist Collector::LatencyAll(Cls c) const {
  LatencyHist all;
  for (int s = 0; s < nShips_; ++s) all.Merge(F(c, s).lat);
  return all;
}

bool Collector::LossAccountingOk(double tol) const {
  for (int c = 0; c < 2; ++c)
    for (int s = 0; s < nShips_; ++s) {
      const FlowRow r = Row(static_cast<Cls>(c), s);
      if (std::fabs(double(r.unaccounted)) > tol * double(std::max<uint64_t>(r.offered, 1))) return false;
    }
  return true;
}

// ---------------------------------------------------------------------------------- writers
namespace {
std::ofstream openOut(const std::string& path) {
  const std::filesystem::path p(path);
  if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("cannot write " + path);
  return f;
}
}  // namespace

void Collector::WriteTelemetryCsv(const std::string& path) const {
  std::ofstream f = openOut(path);
  f << "ship,possible_receptions,sent_pkts,rx_receptions,pdr,mean_delay_ms,mean_hops\n";
  char buf[256];
  for (int s = 0; s < nShips_; ++s) {
    const FlowRow r = Row(Cls::Telemetry, s);
    std::snprintf(buf, sizeof buf, "%d,%llu,%llu,%llu,%.4f,%.4f,%.4f\n", s, (unsigned long long)r.offered,
                  (unsigned long long)r.sent, (unsigned long long)r.rx, r.pdr, r.meanDelayMs, r.meanHops);
    f << buf;
  }
}

void Collector::WriteFlowCsv(const std::string& path, Cls c) const {
  std::ofstream f = openOut(path);
  f << "ship,offered_pkts,sent_pkts,noroute_pkts,rx_pkts,pdr,mean_delay_ms,mean_hops,throughput_kbps,min_burst_kbps,bursts\n";
  char buf[320];
  for (int s = 0; s < nShips_; ++s) {
    const FlowRow r = Row(c, s);
    std::snprintf(buf, sizeof buf, "%d,%llu,%llu,%llu,%llu,%.4f,%.4f,%.4f,%.4f,%.4f,%d\n", s,
                  (unsigned long long)r.offered, (unsigned long long)r.sent, (unsigned long long)r.noRoute,
                  (unsigned long long)r.rx, r.pdr, r.meanDelayMs, r.meanHops, r.throughputKbps, r.minBurstKbps, r.bursts);
    f << buf;
  }
}

void Collector::WriteLatencyCsv(const std::string& path) const {
  std::ofstream f = openOut(path);
  f << "class,ship,count,mean_ms,p50_ms,p95_ms,p99_ms,max_ms\n";
  char buf[256];
  for (int c = 0; c < 2; ++c)
    for (int s = 0; s < nShips_; ++s) {
      const LatencyHist& h = F(static_cast<Cls>(c), s).lat;
      std::snprintf(buf, sizeof buf, "%s,%d,%llu,%.4f,%.4f,%.4f,%.4f,%.4f\n", clsName(static_cast<Cls>(c)), s,
                    (unsigned long long)h.Count(), h.MeanMs(), h.PercentileMs(50), h.PercentileMs(95),
                    h.PercentileMs(99), h.MaxMs());
      f << buf;
    }
  for (int c = 0; c < 2; ++c) {  // all ships of a class
    const LatencyHist h = LatencyAll(static_cast<Cls>(c));
    std::snprintf(buf, sizeof buf, "%s,all,%llu,%.4f,%.4f,%.4f,%.4f,%.4f\n", clsName(static_cast<Cls>(c)),
                  (unsigned long long)h.Count(), h.MeanMs(), h.PercentileMs(50), h.PercentileMs(95),
                  h.PercentileMs(99), h.MaxMs());
    f << buf;
  }
}

void Collector::WriteDropsCsv(const std::string& path, double tol) const {
  std::ofstream f = openOut(path);
  f << "class,ship,offered,delivered";
  for (int d = 0; d < kDropCount; ++d) f << "," << dropName(static_cast<Drop>(d));
  f << ",unaccounted,duplicates,accounting_ok\n";
  char buf[64];
  for (int c = 0; c < 2; ++c)
    for (int s = 0; s < nShips_; ++s) {
      const FlowRow r = Row(static_cast<Cls>(c), s);
      f << clsName(static_cast<Cls>(c)) << "," << s << "," << r.offered << "," << r.rx;
      for (int d = 0; d < kDropCount; ++d) f << "," << r.dropByCause[d];
      const bool ok = std::fabs(double(r.unaccounted)) <= tol * double(std::max<uint64_t>(r.offered, 1));
      std::snprintf(buf, sizeof buf, ",%lld,%llu,%d\n", (long long)r.unaccounted, (unsigned long long)r.duplicates, ok ? 1 : 0);
      f << buf;
    }
}

}  // namespace uavmesh
