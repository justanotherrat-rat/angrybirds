// Loss attribution: hooks the IPv4 drop trace, the Wi-Fi MAC drop trace and the PHY receive-failure trace, and
// reports each lost application packet (identified from its AppHeader) to the Collector with its cause.
#pragma once
#include <map>
#include <string>
#include <vector>

#include "ns3/internet-module.h"
#include "ns3/wifi-module.h"
#include "measurement.h"
#include "network_builder.h"
#include "routing_setup.h"
#include "scenario.h"

namespace uavmesh {

class DropProbes {
 public:
  DropProbes(const Scenario& sc, RadioNetwork& net, const AddressBook& book, Collector& col);
  void Connect();
  // Attempt-level PHY receive failures (every frame, incl. OLSR): node,band,reason,count.
  void WritePhyCsv(const std::string& path) const;
  uint64_t Classified(Drop d) const { return m_classified[static_cast<int>(d)]; }

 private:
  static void OnIpDrop(DropProbes* self, std::string ctx, const ns3::Ipv4Header& h, ns3::Ptr<const ns3::Packet> p,
                       ns3::Ipv4L3Protocol::DropReason reason, ns3::Ptr<ns3::Ipv4> ip, uint32_t ifIndex);
  static void OnArpDrop(DropProbes* self, std::string ctx, ns3::Ptr<const ns3::Packet> p);
  static void OnMacDrop(DropProbes* self, std::string ctx, ns3::WifiMacDropReason reason, ns3::Ptr<const ns3::WifiMpdu> mpdu);
  static void OnPhyDrop(DropProbes* self, std::string ctx, ns3::Ptr<const ns3::Packet> p, ns3::WifiPhyRxfailureReason reason);

  const Scenario& m_sc;
  RadioNetwork& m_net;
  const AddressBook& m_book;
  Collector& m_col;
  std::map<ns3::Mac48Address, int> m_macNode;
  // (rx node, band) -> recent PHY failures (time ns, collision-type?) used to label retry-limit drops
  std::map<std::pair<int, int>, std::vector<std::pair<int64_t, bool>>> m_phyEvents;
  std::map<std::tuple<int, int, int>, uint64_t> m_phyCount;  // (node, band, reason)
  uint64_t m_classified[kDropCount] = {};
};

}  // namespace uavmesh
