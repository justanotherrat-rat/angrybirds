// MAC-level statistics: failed attempts / retry drops per band, per-link ETX (attempts / acknowledged MPDUs)
// and route ETX (sum of link ETX along the routed path, sampled from each node's routing table).
#pragma once
#include <map>
#include <string>
#include <tuple>
#include <vector>

#include "ns3/wifi-module.h"
#include "network_builder.h"
#include "params.h"
#include "routing_setup.h"
#include "scenario.h"

namespace uavmesh {

class MacTracer {
 public:
  MacTracer(const Scenario& sc, const NetworkOptions& opt, RadioNetwork& net, const AddressBook& book);
  void Connect();                    // hook the traces (call before Run)
  void SampleRoutes();               // call 60 s into every step (OLSR only)
  bool EtxEnabled() const { return m_etxOk; }
  bool FailTraceOk() const { return m_failOk; }
  uint64_t FailedAttempts(int band) const { return m_fail[band]; }
  uint64_t RetryDrops(int band) const { return m_drop[band]; }
  // MPDUs still waiting in the Wi-Fi MAC queues of every radio (call before Simulator::Destroy): packets in flight at the end.
  uint64_t QueuedMpdusNow() const;
  void WriteMacCsv(const std::string& path) const;
  void WriteEtxCsvs(const std::string& linkPath, const std::string& routePath) const;

 private:
  struct LinkKey {
    int tx, rx, band;
    bool operator<(const LinkKey& o) const { return std::tie(tx, rx, band) < std::tie(o.tx, o.rx, o.band); }
  };
  struct LinkCount { uint64_t attempts = 0, acked = 0; };
  struct RouteSample { int src, dst; std::string cls; std::vector<LinkKey> path; bool noRoute; };

  static void OnFail(MacTracer* self, std::string ctx, ns3::Mac48Address peer);
  static void OnFinalFail(MacTracer* self, std::string ctx, ns3::Mac48Address peer);
  static void OnTxPsdu(MacTracer* self, std::string ctx, ns3::WifiConstPsduMap psduMap, ns3::WifiTxVector v, double w);
  static void OnAcked(MacTracer* self, std::string ctx, ns3::Ptr<const ns3::WifiMpdu> mpdu);
  void WalkRoute(int src, ns3::Ipv4Address target, const std::string& cls);

  const Scenario& m_sc;
  NetworkOptions m_opt;
  RadioNetwork& m_net;
  const AddressBook& m_book;
  std::map<ns3::Mac48Address, int> m_macNode;
  std::map<LinkKey, LinkCount> m_link;
  std::vector<RouteSample> m_routes;
  uint64_t m_fail[2] = {0, 0}, m_drop[2] = {0, 0};
  bool m_failOk = false, m_etxOk = false;
};

}  // namespace uavmesh
