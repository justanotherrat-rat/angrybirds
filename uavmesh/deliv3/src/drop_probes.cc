#include "drop_probes.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "ns3/wifi-mpdu.h"
#include "traffic.h"

namespace uavmesh {
using namespace ns3;

namespace {
int NodeFromContext(const std::string& ctx) {
  const auto at = ctx.find("NodeList/");
  return at == std::string::npos ? -1 : std::stoi(ctx.substr(at + 9));
}
int BandFromContext(const std::string& ctx) {  // devices were installed L first, then Ku
  const auto at = ctx.find("DeviceList/");
  return at == std::string::npos ? 0 : (std::stoi(ctx.substr(at + 11)) == 0 ? 0 : 1);
}
// PHY failures that mean "another transmission got in the way" vs "the signal was too weak to detect/decode".
bool IsCollision(WifiPhyRxfailureReason r) {
  switch (r) {
    case RXING: case TXING: case BUSY_DECODING_PREAMBLE: case RECEPTION_ABORTED_BY_TX: case SIGNAL_DETECTION_ABORTED_BY_TX:
    case PREAMBLE_DETECTION_PACKET_SWITCH: case FRAME_CAPTURE_PACKET_SWITCH:
      return true;
    default:
      return false;
  }
}
bool IsWeakSignal(WifiPhyRxfailureReason r) {
  switch (r) {
    case PREAMBLE_DETECT_FAILURE: case L_SIG_FAILURE: case HT_SIG_FAILURE: case SIG_A_FAILURE: case SIG_B_FAILURE:
    case U_SIG_FAILURE: case EHT_SIG_FAILURE:
      return true;
    default:
      return false;
  }
}
}  // namespace

DropProbes::DropProbes(const Scenario& sc, RadioNetwork& net, const AddressBook& book, Collector& col)
    : m_sc(sc), m_net(net), m_book(book), m_col(col) {
  for (int n = 0; n < sc.nNodes; ++n) {
    m_macNode[Mac48Address::ConvertFrom(net.devL.Get(n)->GetAddress())] = n;
    m_macNode[Mac48Address::ConvertFrom(net.devKu.Get(n)->GetAddress())] = n;
  }
}

void DropProbes::Connect() {
  Config::Connect("/NodeList/*/$ns3::Ipv4L3Protocol/Drop", MakeBoundCallback(&DropProbes::OnIpDrop, this));
  // Packets dropped while ARP resolves a neighbour (ns-3 queues only a few per entry): counted as ip_drop.
  // ArpL3Protocol::Drop fires when the 3-packet pending queue of a neighbour overflows; the cache's own Drop fires
  // when resolution fails after all retries.
  Config::ConnectFailSafe("/NodeList/*/$ns3::ArpL3Protocol/Drop", MakeBoundCallback(&DropProbes::OnArpDrop, this));
  Config::ConnectFailSafe("/NodeList/*/$ns3::ArpL3Protocol/CacheList/*/Drop", MakeBoundCallback(&DropProbes::OnArpDrop, this));
  Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/DroppedMpdu", MakeBoundCallback(&DropProbes::OnMacDrop, this));
  Config::Connect("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phys/*/PhyRxDrop", MakeBoundCallback(&DropProbes::OnPhyDrop, this));
}

void DropProbes::OnIpDrop(DropProbes* self, std::string ctx, const Ipv4Header&, Ptr<const Packet> p,
                          Ipv4L3Protocol::DropReason reason, Ptr<Ipv4>, uint32_t) {
  FlowId f;
  if (!ExtractFlow(p, false, false, &f) && !ExtractFlow(p, false, true, &f)) return;
  Drop cause = Drop::IpDrop;
  if (reason == Ipv4L3Protocol::DROP_TTL_EXPIRED) cause = Drop::Ttl;
  else if (reason == Ipv4L3Protocol::DROP_NO_ROUTE && NodeFromContext(ctx) == f.src) cause = Drop::NoRoute;
  self->m_col.DroppedPacket(f.cls, f.src, f.dst, f.burst, f.seq, cause);
  ++self->m_classified[static_cast<int>(cause)];
}

void DropProbes::OnArpDrop(DropProbes* self, std::string, Ptr<const Packet> p) {
  FlowId f;
  if (!ExtractFlow(p, false, true, &f) && !ExtractFlow(p, false, false, &f)) return;
  self->m_col.DroppedPacket(f.cls, f.src, f.dst, f.burst, f.seq, Drop::IpDrop);
  ++self->m_classified[static_cast<int>(Drop::IpDrop)];
}

void DropProbes::OnPhyDrop(DropProbes* self, std::string ctx, Ptr<const Packet>, WifiPhyRxfailureReason reason) {
  const int node = NodeFromContext(ctx), band = BandFromContext(ctx);
  ++self->m_phyCount[{node, band, static_cast<int>(reason)}];
  const bool coll = IsCollision(reason);
  if (!coll && !IsWeakSignal(reason)) return;
  auto& ev = self->m_phyEvents[{node, band}];
  const int64_t now = Simulator::Now().GetNanoSeconds();
  if (ev.size() > 8192) {  // keep only the last 10 s
    ev.erase(std::remove_if(ev.begin(), ev.end(), [&](const auto& e) { return e.first < now - 10000000000LL; }), ev.end());
  }
  ev.push_back({now, coll});
}

void DropProbes::OnMacDrop(DropProbes* self, std::string ctx, WifiMacDropReason reason, Ptr<const WifiMpdu> mpdu) {
  FlowId f;
  if (!ExtractFlow(mpdu->GetPacket(), true, true, &f)) return;
  Drop cause = Drop::QueueDrop;  // enqueue failure, lifetime expiry, old QoS packet
  if (reason == WIFI_MAC_DROP_REACHED_RETRY_LIMIT) {
    cause = Drop::MacRetry;
    // Label by what the receiver saw while this frame was waiting/retrying: collisions vs weak signal.
    const auto rx = self->m_macNode.find(mpdu->GetHeader().GetAddr1());
    if (rx != self->m_macNode.end()) {
      const int64_t t0 = mpdu->GetTimestamp().GetNanoSeconds();
      int coll = 0, weak = 0;
      auto it = self->m_phyEvents.find({rx->second, BandFromContext(ctx)});
      if (it != self->m_phyEvents.end())
        for (const auto& e : it->second)
          if (e.first >= t0) (e.second ? coll : weak)++;
      if (coll + weak > 0) cause = weak >= coll ? Drop::PhyLowSnr : Drop::PhyCollision;
    }
  }
  self->m_col.DroppedPacket(f.cls, f.src, f.dst, f.burst, f.seq, cause);
  ++self->m_classified[static_cast<int>(cause)];
}

void DropProbes::WritePhyCsv(const std::string& path) const {
  const std::filesystem::path p(path);
  if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
  std::ofstream f(path, std::ios::binary);
  f << "node,band,reason,count\n";
  for (const auto& kv : m_phyCount) {
    std::ostringstream os;
    os << static_cast<WifiPhyRxfailureReason>(std::get<2>(kv.first));
    f << std::get<0>(kv.first) << "," << (std::get<1>(kv.first) ? "Ku" : "L") << "," << os.str() << "," << kv.second << "\n";
  }
}

}  // namespace uavmesh
