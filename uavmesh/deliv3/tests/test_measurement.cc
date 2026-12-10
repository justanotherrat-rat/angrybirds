// T11 (burst measurement), T6 logic (loss accounting), latency, hops, duplicates, CSV formats.
#include <cmath>
#include <fstream>
#include <sstream>

#include "measurement.h"
#include "testing.h"

using namespace uavmesh;

namespace {
constexpr int64_t kMs = 1000000;

// Feed one Ku burst: n packets of `bytes`, paced at `gapNs`, constant latency.
void feedBurst(Collector& c, int ship, int burst, int n, uint32_t bytes, int64_t t0, int64_t gapNs, int64_t latNs,
               int lossEvery = 0) {
  c.Offer(Cls::Data, ship, burst, n);
  for (int k = 0; k < n; ++k) {
    const int64_t ts = t0 + k * gapNs;
    c.Sent(Cls::Data, ship, burst, bytes, ts);
    if (lossEvery && k % lossEvery == lossEvery - 1) { c.Dropped(Cls::Data, ship, Drop::MacRetry); continue; }
    c.Received(Cls::Data, ship, 5, burst, k, bytes, 1, ts, ts + latNs);
  }
}
}  // namespace

TEST(T11_ku_burst_10MB_at_known_pacing_rate) {
  Collector c(5);
  const uint32_t S = 2200;
  const int n = 10000000 / S;                                 // 4545 packets ~ 10 MB
  const double R = 40e6;                                       // pacing 40 Mbps
  const int64_t gap = static_cast<int64_t>(S * 8.0 / R * 1e9);  // 440 us
  feedBurst(c, 0, 0, n, S, 30 * 1000 * kMs, gap, 1 * kMs);
  const FlowRow r = c.Row(Cls::Data, 0);
  CHECK_NEAR(r.throughputKbps, R / 1000.0, 0.02 * R / 1000.0);  // within 2%
  CHECK(r.bursts == 1 && r.pdr == 1.0 && r.unaccounted == 0);
  CHECK_NEAR(r.throughputKbps, r.minBurstKbps, 1e-9);
}

TEST(T11_l_band_round_10MB_across_destinations) {
  // One ship, 4 destinations, dest-major train, 2200 B every 3 ms => 5.867 Mbps; delivery latency differs by destination.
  Collector c(5);
  const uint32_t S = 2200;
  const int perDest = 1136;  // 4 * 1136 * 2200 B ~ 10 MB
  const int64_t gap = 3 * kMs;
  c.Offer(Cls::Telemetry, 0, 0, 4 * perDest);
  int64_t t = 0;
  for (int d = 1; d <= 4; ++d)
    for (int k = 0; k < perDest; ++k, t += gap) {
      c.Sent(Cls::Telemetry, 0, 0, S, t);
      c.Received(Cls::Telemetry, 0, d, 0, k, S, d == 1 ? 1 : 2, t, t + d * 5 * kMs);  // 5..20 ms
    }
  const FlowRow r = c.Row(Cls::Telemetry, 0);
  const double expectedKbps = S * 8.0 / 0.003 / 1000.0;
  CHECK_NEAR(r.throughputKbps, expectedKbps, 0.02 * expectedKbps);
  CHECK(r.rx == uint64_t(4 * perDest) && r.pdr == 1.0);
  CHECK_NEAR(r.meanHops, 1.75, 1e-9);  // 1136 one-hop + 3*1136 two-hop packets
}

TEST(burst_throughput_definition_first_send_to_last_receive) {
  Collector c(1);
  c.Offer(Cls::Data, 0, 0, 2);
  c.Sent(Cls::Data, 0, 0, 1000, 1000 * kMs);                       // first sent at 1.000 s
  c.Sent(Cls::Data, 0, 0, 1000, 1100 * kMs);
  c.Received(Cls::Data, 0, 1, 0, 1, 1000, 1, 1100 * kMs, 1500 * kMs);  // only the 2nd packet arrives (the 1st was lost)
  c.Dropped(Cls::Data, 0, Drop::PhyLowSnr);
  // 1000 B over (1.5 s - 1.0 s): the clock starts at the first packet SENT even though it was lost
  CHECK_NEAR(c.Row(Cls::Data, 0).throughputKbps, 1000 * 8 / 0.5 / 1000.0, 1e-9);
}

TEST(multiple_bursts_mean_min_and_empty_burst_counts_as_zero) {
  Collector c(1);
  const int64_t gap = 1 * kMs;
  feedBurst(c, 0, 0, 1000, 1000, 0, gap, 0);                  // ~8 Mbps
  feedBurst(c, 0, 1, 1000, 1000, 360000 * kMs, gap, 0);
  c.Offer(Cls::Data, 0, 2, 1000);                              // third burst offered but nothing ever sent/received
  c.Dropped(Cls::Data, 0, Drop::NoRoute, 1000);
  const FlowRow r = c.Row(Cls::Data, 0);
  CHECK(r.bursts == 3);
  const double one = 1000.0 * 1000 * 8.0 / (999 * 1e-3) / 1000.0;  // 1e6 bytes / (last rx - first tx), kbps
  CHECK_NEAR(r.throughputKbps, 2 * one / 3.0, 1e-6);
  CHECK_NEAR(r.minBurstKbps, 0.0, 1e-12);
  CHECK(r.noRoute == 1000);
}

TEST(T6_loss_accounting_identity_and_detection_of_unaccounted_packets) {
  Collector c(2);
  feedBurst(c, 0, 0, 1000, 1000, 0, kMs, 0, /*lossEvery=*/10);  // 10% lost, every loss attributed
  FlowRow r = c.Row(Cls::Data, 0);
  CHECK(r.offered == 1000 && r.rx == 900 && r.dropByCause[int(Drop::MacRetry)] == 100 && r.unaccounted == 0);
  CHECK_NEAR(r.pdr, 0.9, 1e-12);
  CHECK(c.LossAccountingOk());
  // ship 1: packets vanish without a recorded cause -> must be flagged
  c.Offer(Cls::Data, 1, 0, 100);
  for (int k = 0; k < 90; ++k) { c.Sent(Cls::Data, 1, 0, 1000, k); c.Received(Cls::Data, 1, 5, 0, k, 1000, 1, k, k + 1); }
  CHECK(c.Row(Cls::Data, 1).unaccounted == 10);
  CHECK(!c.LossAccountingOk());
  c.Dropped(Cls::Data, 1, Drop::QueueDrop, 10);
  CHECK(c.LossAccountingOk());
  // tolerance: 1 unaccounted out of 1000 passes at 0.1%, 2 do not
  Collector d(1);
  d.Offer(Cls::Data, 0, 0, 1000);
  for (int k = 0; k < 999; ++k) d.Received(Cls::Data, 0, 5, 0, k, 100, 1, 0, 1);
  CHECK(d.LossAccountingOk(0.001));
  d.Offer(Cls::Data, 0, 1, 0);  // no change
  Collector e(1);
  e.Offer(Cls::Data, 0, 0, 1000);
  for (int k = 0; k < 998; ++k) e.Received(Cls::Data, 0, 5, 0, k, 100, 1, 0, 1);
  CHECK(!e.LossAccountingOk(0.001));
}

TEST(duplicates_are_ignored_and_counted) {
  Collector c(1);
  c.Offer(Cls::Data, 0, 0, 2);
  CHECK(c.Received(Cls::Data, 0, 5, 0, 0, 500, 1, 0, 10));
  CHECK(!c.Received(Cls::Data, 0, 5, 0, 0, 500, 1, 0, 20));
  const FlowRow r = c.Row(Cls::Data, 0);
  CHECK(r.rx == 1 && r.duplicates == 1);
  // same seq to a different destination is a different packet (telemetry fan-out)
  CHECK(c.Received(Cls::Data, 0, 4, 0, 0, 500, 1, 0, 30));
}

TEST(latency_percentiles_within_resolution) {
  LatencyHist h;
  for (int ms = 1; ms <= 100; ++ms) h.Add(ms * kMs);
  CHECK_NEAR(h.PercentileMs(50), 50.0, 0.5);
  CHECK_NEAR(h.PercentileMs(95), 95.0, 0.7);
  CHECK_NEAR(h.PercentileMs(99), 99.0, 0.7);
  CHECK_NEAR(h.MaxMs(), 100.0, 1e-9);
  CHECK_NEAR(h.MeanMs(), 50.5, 1e-9);
  LatencyHist a, b;
  a.Add(10 * kMs); b.Add(30 * kMs);
  a.Merge(b);
  CHECK(a.Count() == 2 && std::fabs(a.MeanMs() - 20.0) < 1e-9 && a.MaxMs() == 30.0);
  LatencyHist one;
  one.Add(7 * kMs);
  CHECK_NEAR(one.PercentileMs(99), 7.0, 0.04);  // a single sample is clamped to [min,max]
  CHECK(LatencyHist().PercentileMs(50) == 0.0);
}

TEST(csv_files_have_the_exact_columns_other_tools_parse) {
  Collector c(2);
  feedBurst(c, 0, 0, 100, 1000, 0, kMs, 2 * kMs);
  c.Offer(Cls::Telemetry, 1, 0, 4);
  for (int d = 0; d < 4; ++d) { c.Sent(Cls::Telemetry, 1, 0, 128, d * kMs); c.Received(Cls::Telemetry, 1, d, 0, 0, 128, 2, d * kMs, d * kMs + 3 * kMs); }
  const std::string dir = ::testing::tmpdir();
  c.WriteFlowCsv(dir + "/d.csv", Cls::Data);
  c.WriteFlowCsv(dir + "/l.csv", Cls::Telemetry);
  c.WriteTelemetryCsv(dir + "/t.csv");
  c.WriteLatencyCsv(dir + "/lat.csv");
  c.WriteDropsCsv(dir + "/drops.csv");
  auto first = [](const std::string& p) { std::ifstream f(p); std::string l; std::getline(f, l); return l; };
  auto lines = [](const std::string& p) { std::ifstream f(p); std::string l; int n = 0; while (std::getline(f, l)) ++n; return n; };
  CHECK(first(dir + "/d.csv") == "ship,offered_pkts,sent_pkts,noroute_pkts,rx_pkts,pdr,mean_delay_ms,mean_hops,throughput_kbps,min_burst_kbps,bursts");
  CHECK(first(dir + "/l.csv") == first(dir + "/d.csv"));
  CHECK(first(dir + "/t.csv") == "ship,possible_receptions,sent_pkts,rx_receptions,pdr,mean_delay_ms,mean_hops");
  CHECK(first(dir + "/lat.csv") == "class,ship,count,mean_ms,p50_ms,p95_ms,p99_ms,max_ms");
  CHECK(first(dir + "/drops.csv").find("offered,delivered,no_route,ip_drop,queue_drop,mac_retry_drop,phy_low_snr,phy_collision,ttl_expired,other,unaccounted") == 11);
  CHECK(lines(dir + "/d.csv") == 3 && lines(dir + "/lat.csv") == 1 + 2 * 2 + 2 && lines(dir + "/drops.csv") == 1 + 2 * 2);
  // identical input -> byte-identical files
  Collector c2(2);
  feedBurst(c2, 0, 0, 100, 1000, 0, kMs, 2 * kMs);
  c2.Offer(Cls::Telemetry, 1, 0, 4);
  for (int d = 0; d < 4; ++d) { c2.Sent(Cls::Telemetry, 1, 0, 128, d * kMs); c2.Received(Cls::Telemetry, 1, d, 0, 0, 128, 2, d * kMs, d * kMs + 3 * kMs); }
  c2.WriteDropsCsv(dir + "/drops2.csv");
  std::ifstream a(dir + "/drops.csv"), b(dir + "/drops2.csv");
  std::stringstream sa, sb; sa << a.rdbuf(); sb << b.rdbuf();
  CHECK(sa.str() == sb.str());
}

TEST(identity_drops_first_cause_wins_and_delivered_packets_are_not_losses) {
  Collector c(1);
  c.Offer(Cls::Data, 0, 0, 4);
  for (int k = 0; k < 4; ++k) c.Sent(Cls::Data, 0, 0, 100, k);
  c.DroppedPacket(Cls::Data, 0, 5, 0, 0, Drop::QueueDrop);
  c.DroppedPacket(Cls::Data, 0, 5, 0, 0, Drop::MacRetry);   // second event for the same packet: ignored
  c.DroppedPacket(Cls::Data, 0, 5, 0, 1, Drop::MacRetry);   // MAC gave up (ACKs lost) ...
  c.Received(Cls::Data, 0, 5, 0, 1, 100, 1, 1, 9);           // ... but the data did arrive
  c.DroppedPacket(Cls::Data, 0, 5, 0, 2, Drop::Ttl);
  c.Received(Cls::Data, 0, 5, 0, 3, 100, 1, 3, 9);
  const FlowRow r = c.Row(Cls::Data, 0);
  CHECK(r.rx == 2);
  CHECK(r.dropByCause[int(Drop::QueueDrop)] == 1 && r.dropByCause[int(Drop::Ttl)] == 1 && r.dropByCause[int(Drop::MacRetry)] == 0);
  CHECK(r.unaccounted == 0 && c.LossAccountingOk());
  c.DroppedPacket(Cls::Data, 0, 5, 0, 99, Drop::NoRoute);    // an extra drop for a packet that was never offered
  CHECK(c.Row(Cls::Data, 0).unaccounted == -1);
}
