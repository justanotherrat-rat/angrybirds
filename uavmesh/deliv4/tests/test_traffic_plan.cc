// Traffic schedule, option validation and identity-based drop accounting.
#include <algorithm>
#include <cmath>

#include "measurement.h"
#include "params.h"
#include "testing.h"
#include "traffic_plan.h"

using namespace uavmesh;

namespace {
TrafficOptions opts(std::vector<std::string> args) {
  FlagSet f;
  f.parse(args);
  return trafficOptionsFromFlags(f);
}
}  // namespace

TEST(traffic_options_validation) {
  const TrafficOptions d = opts({});
  CHECK(d.telemetryBytes == 128 && d.dataPktSize == 1024 && d.dataBytes == 500000 && d.dataBurstRateMbps == 0.0);
  CHECK_THROWS_WITH(opts({"--dataPktSize=2300"}), "between 24");
  CHECK_THROWS_WITH(opts({"--telemetryBytes=20"}), "application header");
  CHECK_THROWS_WITH(opts({"--telemetryBurstPkts=0"}), "telemetryBurstPkts");
  CHECK_THROWS_WITH(opts({"--dataPktGapMs=0"}), "must be > 0");
  CHECK(opts({"--dataPktSize=2200", "--dataBurstRateMbps=40"}).dataBurstRateMbps == 40.0);
  FlagSet f;
  FlagSet g;
  g.parse({"--burstSync=1"});
  CHECK_THROWS_WITH(networkOptionsFromFlags(g), "burstSync=1 is not supported");  // ... rejected by the options
}

TEST(traffic_data_plan_matches_the_settings) {
  const TrafficOptions t = opts({"--dataPktSize=2200", "--dataBytes=10000000", "--dataBurstRateMbps=40"});
  CHECK(dataPacketsPerBurst(t) == 4545);
  CHECK_NEAR(dataGapSeconds(t), 2200 * 8.0 / 40e6, 1e-12);                   // 440 us
  const auto b = planDataBursts(t, 5, 3600.0);
  CHECK(b.size() == 50);                                                       // 10 bursts per ship, 6 minutes apart
  CHECK_NEAR(b[0].startS, 30.0, 1e-9);
  CHECK_NEAR(b[1].startS, 390.0, 1e-9);
  int ship2 = 0;
  for (const auto& x : b) if (x.ship == 2 && x.burst == 0) { CHECK_NEAR(x.startS, 30.0 + 2 * 72.0, 1e-9); ++ship2; }
  CHECK(ship2 == 1);                                                           // staggered: ship s starts s/N of a period late
  for (const auto& x : b) CHECK(x.lastSendS() + t.drainS <= 3600.0);          // every offered burst can finish
  CHECK_NEAR(b[0].lastSendS() - b[0].startS, 4544 * 2200 * 8.0 / 40e6, 1e-6);  // ~2.0 s per burst
  CHECK(planDataBursts(t, 5, 31.0).empty());                                   // shorter than one burst -> nothing offered
  // default pacing by gap when no rate is set
  const TrafficOptions g = opts({});
  CHECK_NEAR(dataGapSeconds(g), 0.005, 1e-12);
  CHECK(dataPacketsPerBurst(g) == 488);                                        // 500000 / 1024 (integer division, as before)
  // fewer than one packet's worth of bytes still sends one
  CHECK(dataPacketsPerBurst(opts({"--dataBytes=10"})) == 1);
}

TEST(traffic_telemetry_plan_and_order) {
  const TrafficOptions t = opts({"--telemetryBurstPkts=3", "--telemetryPktGapUs=3000", "--telemetryBytes=2200"});
  const auto r = planTelemetryRounds(t, 5, 6, 100.0);
  CHECK(!r.empty() && r[0].packets == 15);                                      // (6-1) destinations x 3 packets
  CHECK_NEAR(r[0].startS, 30.0, 1e-9);
  CHECK_NEAR(r[1].startS, 35.0, 1e-9);
  for (const auto& x : r) if (x.ship == 3 && x.round == 0) CHECK_NEAR(x.startS, 30.0 + 3.0, 1e-9);  // period/N = 1 s stagger
  for (const auto& x : r) CHECK(x.lastSendS() + t.drainS <= 100.0);
  CHECK_NEAR(r[0].gapS, 0.003, 1e-12);

  const auto dest = telemetrySendOrder(4, 1, 2, "dest");      // ship 1 -> nodes 0,2,3
  CHECK(dest.size() == 6);
  CHECK(dest[0].dst == 0 && dest[0].seq == 0 && dest[1].dst == 0 && dest[1].seq == 1 && dest[2].dst == 2 && dest[5].dst == 3 && dest[5].seq == 1);
  const auto il = telemetrySendOrder(4, 1, 2, "interleave");
  CHECK(il.size() == 6);
  CHECK(il[0].dst == 0 && il[0].seq == 0 && il[1].dst == 2 && il[1].seq == 0 && il[2].dst == 3 && il[3].dst == 0 && il[3].seq == 1);
  // both orders send exactly the same set of (dst, seq) packets
  auto key = [](const TelemetrySend& s) { return s.dst * 100 + int(s.seq); };
  std::vector<int> a, b;
  for (auto& s : dest) a.push_back(key(s));
  for (auto& s : il) b.push_back(key(s));
  std::sort(a.begin(), a.end()); std::sort(b.begin(), b.end());
  CHECK(a == b);
  CHECK_THROWS_WITH(telemetrySendOrder(4, 1, 2, "random"), "dest or interleave");
}

TEST(traffic_max_concurrent) {
  CHECK(maxConcurrent({{0, 2}, {3, 5}, {6, 8}}) == 1);
  CHECK(maxConcurrent({{0, 4}, {1, 5}, {2, 3}}) == 3);
  CHECK(maxConcurrent({{0, 2}, {2, 4}}) == 1);  // back-to-back does not overlap
  CHECK(maxConcurrent({}) == 0);
}

TEST(collector_identity_drops_first_cause_wins_and_delivered_is_not_lost) {
  Collector c(1);
  c.Offer(Cls::Data, 0, 0, 4);
  for (uint32_t k = 0; k < 4; ++k) c.Sent(Cls::Data, 0, 0, 1000, k);
  c.Received(Cls::Data, 0, 5, 0, 0, 1000, 1, 0, 10);                    // delivered
  c.DroppedPacket(Cls::Data, 0, 5, 0, 1, Drop::QueueDrop);              // dropped at a queue
  c.DroppedPacket(Cls::Data, 0, 5, 0, 1, Drop::MacRetry);               // later event for the same packet: ignored
  c.DroppedPacket(Cls::Data, 0, 5, 0, 2, Drop::MacRetry);               // retry limit hit ...
  c.Received(Cls::Data, 0, 5, 0, 2, 1000, 1, 2, 12);                    // ... but the frame had in fact been delivered (ACK lost)
  const FlowRow r = c.Row(Cls::Data, 0);
  CHECK(r.rx == 2 && r.dropByCause[int(Drop::QueueDrop)] == 1 && r.dropByCause[int(Drop::MacRetry)] == 0);
  CHECK(r.unaccounted == 1);                                            // packet 3 vanished without a cause
  c.DroppedPacket(Cls::Data, 0, 5, 0, 3, Drop::NoRoute);
  const FlowRow r2 = c.Row(Cls::Data, 0);
  CHECK(r2.unaccounted == 0 && r2.noRoute == 1 && c.LossAccountingOk());
  // count-based and identity-based drops add up
  c.Offer(Cls::Data, 0, 1, 2);
  c.Dropped(Cls::Data, 0, Drop::Ttl);
  c.DroppedPacket(Cls::Data, 0, 5, 1, 0, Drop::IpDrop);
  const FlowRow r3 = c.Row(Cls::Data, 0);
  CHECK(r3.dropByCause[int(Drop::Ttl)] == 1 && r3.dropByCause[int(Drop::IpDrop)] == 1 && r3.unaccounted == 0 + 0);
}

TEST(collector_totals) {
  Collector c(2);
  for (int s = 0; s < 2; ++s) {
    c.Offer(Cls::Telemetry, s, 0, 10);
    for (int k = 0; k < 10; ++k) {
      c.Sent(Cls::Telemetry, s, 0, 100, k * 1000000LL);
      if (k < 8) c.Received(Cls::Telemetry, s, 9, 0, k, 100, s + 1, k * 1000000LL, k * 1000000LL + (s + 1) * 2000000LL);
    }
  }
  const FlowRow t = c.Total(Cls::Telemetry);
  CHECK(t.offered == 20 && t.rx == 16 && std::fabs(t.pdr - 0.8) < 1e-12);
  CHECK_NEAR(t.meanDelayMs, 3.0, 0.02);        // (2 ms + 4 ms) / 2 with equal counts
  CHECK_NEAR(t.meanHops, 1.5, 1e-12);
}
