// Internet stack, addressing and routing layout (Section 7), plus the automated route audit (R3).
#pragma once
#include <iosfwd>
#include <map>
#include <string>
#include <vector>

#include "ns3/internet-module.h"
#include "ns3/olsr-routing-protocol.h"
#include "network_builder.h"
#include "params.h"
#include "scenario.h"

namespace uavmesh {

// L subnet 10.1.1.0/24, Ku subnet 10.1.2.0/24, host n+1 on both. Interface indices are LOOKED UP
// from the devices, never assumed.
struct AddressBook {
  std::vector<ns3::Ipv4Address> l, ku;  // per node
  std::vector<uint32_t> lIf, kuIf;      // IPv4 interface index per node
  std::map<ns3::Ipv4Address, int> nodeOf;
  std::map<ns3::Ipv4Address, bool> isKuAddr;
  bool Known(ns3::Ipv4Address a) const { return nodeOf.count(a) > 0; }
};

// Layout (R1/R2):
//  * pinDataKu (default): OLSR is told to ignore the Ku interface (found by device lookup), and the
//    static table keeps ONLY the connected Ku subnet route, so Ku addresses are reached directly over
//    Ku and can never be detoured over L; L addresses are routed by OLSR across multiple hops, with no
//    blind one-hop fallback. With AODV the static table is queried first (AODV has no interface
//    exclusion, so L-over-Ku detours there are possible and are reported by the audit).
//  * pinDataKu=0: the routing protocol runs on both interfaces (legacy behaviour).
AddressBook InstallInternet(RadioNetwork& net, const NetworkOptions& opt);

// The OLSR agent of a node (looked up inside the list router), or nullptr.
ns3::Ptr<ns3::olsr::RoutingProtocol> OlsrOf(ns3::Ptr<ns3::Node> node);

class RoutingAudit {
 public:
  RoutingAudit(const Scenario& sc, const ModelParams& mp, const NetworkOptions& opt, RadioNetwork& net,
               const AddressBook& book, const std::string& outPrefix);
  // Schedule an audit at absolute time tS using the LoS graph of `step`.
  void ScheduleAt(double tS, int step);
  int Violations() const { return static_cast<int>(m_violations.size()); }
  const std::vector<std::string>& ViolationList() const { return m_violations; }
  void Report(std::ostream& os) const;

 private:
  void Run(int step);
  const Scenario& m_sc;
  ModelParams m_mp;
  NetworkOptions m_opt;
  RadioNetwork& m_net;
  const AddressBook& m_book;
  std::string m_out;
  std::vector<std::string> m_violations, m_summary;
  bool m_routesFileStarted = false;
};

}  // namespace uavmesh
