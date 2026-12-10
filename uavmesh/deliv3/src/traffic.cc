#include "traffic.h"

#include <algorithm>
#include <cmath>

#include "ns3/ipv4-header.h"
#include "ns3/ipv4-l3-protocol.h"
#include "ns3/llc-snap-header.h"
#include "ns3/udp-header.h"
#include "ns3/udp-socket-factory.h"

namespace uavmesh {
using namespace ns3;

namespace {
constexpr uint16_t kMagic = 0x5555;
}

// ------------------------------------------------------------------------------------------ header
NS_OBJECT_ENSURE_REGISTERED(AppHeader);

TypeId AppHeader::GetTypeId() {
  static TypeId tid = TypeId("uavmesh::AppHeader").SetParent<Header>().SetGroupName("Network").AddConstructor<AppHeader>();
  return tid;
}

void AppHeader::Serialize(Buffer::Iterator i) const {
  i.WriteHtonU16(kMagic);
  i.WriteU8(cls);
  i.WriteU8(0);
  i.WriteHtonU16(src);
  i.WriteHtonU16(dst);
  i.WriteHtonU32(burst);
  i.WriteHtonU32(seq);
  i.WriteHtonU64(static_cast<uint64_t>(tSendNs));
}

uint32_t AppHeader::Deserialize(Buffer::Iterator i) {
  valid = i.ReadNtohU16() == kMagic;
  cls = i.ReadU8();
  i.ReadU8();
  src = i.ReadNtohU16();
  dst = i.ReadNtohU16();
  burst = i.ReadNtohU32();
  seq = i.ReadNtohU32();
  tSendNs = static_cast<int64_t>(i.ReadNtohU64());
  return kAppHeaderBytes;
}

void AppHeader::Print(std::ostream& os) const {
  os << "cls=" << int(cls) << " " << src << "->" << dst << " burst=" << burst << " seq=" << seq;
}

bool ExtractFlow(Ptr<const Packet> p, bool hasLlc, bool hasIp, FlowId* out) {
  Ptr<Packet> c = p->Copy();
  if (hasLlc) {
    if (c->GetSize() < 8) return false;
    LlcSnapHeader llc;
    c->RemoveHeader(llc);
    if (hasIp && llc.GetType() != 0x0800) return false;
  }
  if (hasIp) {
    if (c->GetSize() < 20) return false;
    Ipv4Header ip;
    c->RemoveHeader(ip);
    if (ip.GetProtocol() != 17) return false;
  }
  if (c->GetSize() < 8 + static_cast<uint32_t>(kAppHeaderBytes)) return false;
  UdpHeader udp;
  c->RemoveHeader(udp);
  const uint16_t port = udp.GetDestinationPort();
  if (port != kTelemetryPort && port != kDataPort) return false;
  AppHeader h;
  c->PeekHeader(h);
  if (!h.valid || h.cls > 1) return false;
  *out = FlowId{static_cast<Cls>(h.cls), h.src, h.dst, static_cast<int>(h.burst), h.seq};
  return true;
}

// ------------------------------------------------------------------------------------------ manager
TrafficManager::TrafficManager(const Scenario& sc, const NetworkOptions& opt, const TrafficOptions& to,
                               RadioNetwork& net, const AddressBook& book, Collector& col, double simTimeS)
    : m_sc(sc), m_opt(opt), m_to(to), m_net(net), m_book(book), m_col(col), m_simTime(simTimeS) {
  m_stepTx.assign(sc.nSteps, 0);
  m_stepRx.assign(sc.nSteps, 0);
}

size_t TrafficManager::StepOf(double tS) const {
  return std::min<size_t>(static_cast<size_t>(tS / m_sc.stepS), static_cast<size_t>(m_sc.nSteps - 1));
}

void TrafficManager::Install() {
  UintegerValue ttl;
  m_net.nodes.Get(0)->GetObject<Ipv4L3Protocol>()->GetAttribute("DefaultTtl", ttl);
  m_defaultTtl = static_cast<int>(ttl.Get());

  // Sinks: every node receives telemetry (L addresses); every UAV also receives data (Ku address).
  for (int n = 0; n < m_sc.nNodes; ++n) {
    Ptr<Node> node = m_net.nodes.Get(n);
    Ptr<Socket> t = Socket::CreateSocket(node, UdpSocketFactory::GetTypeId());
    t->Bind(InetSocketAddress(Ipv4Address::GetAny(), kTelemetryPort));
    t->SetIpRecvTtl(true);
    t->SetRecvCallback(MakeBoundCallback(&TrafficManager::OnRecv, this, n, Cls::Telemetry));
    m_sinks.push_back(t);
    if (m_sc.isUav(n)) {
      Ptr<Socket> d = Socket::CreateSocket(node, UdpSocketFactory::GetTypeId());
      d->Bind(InetSocketAddress(Ipv4Address::GetAny(), kDataPort));
      d->SetIpRecvTtl(true);
      d->SetRecvCallback(MakeBoundCallback(&TrafficManager::OnRecv, this, n, Cls::Data));
      m_sinks.push_back(d);
    }
  }

  // Senders: one socket per ship and class, destination chosen per packet.
  for (int s = 0; s < m_sc.nShips; ++s) {
    Ptr<Socket> d = Socket::CreateSocket(m_net.nodes.Get(s), UdpSocketFactory::GetTypeId());
    d->Bind();
    Ptr<Socket> t = Socket::CreateSocket(m_net.nodes.Get(s), UdpSocketFactory::GetTypeId());
    t->Bind();
    if (m_to.telemetryQos) t->SetIpTos(0xb8);  // EF -> highest Wi-Fi access category (needs a QoS MAC on L)
    m_dataSock.push_back(d);
    m_telSock.push_back(t);
    m_order.push_back(telemetrySendOrder(m_sc.nNodes, s, m_to.telemetryBurstPkts, m_to.telemetryOrder));
  }

  m_bursts = planDataBursts(m_to, m_sc.nShips, m_simTime);
  for (size_t i = 0; i < m_bursts.size(); ++i) {
    m_col.Offer(Cls::Data, m_bursts[i].ship, m_bursts[i].burst, m_bursts[i].packets);
    Simulator::Schedule(Seconds(m_bursts[i].startS), &TrafficManager::SendData, this, i, uint64_t(0));
  }
  m_rounds = planTelemetryRounds(m_to, m_sc.nShips, m_sc.nNodes, m_simTime);
  for (size_t i = 0; i < m_rounds.size(); ++i) {
    m_col.Offer(Cls::Telemetry, m_rounds[i].ship, m_rounds[i].round, m_rounds[i].packets);
    Simulator::Schedule(Seconds(m_rounds[i].startS), &TrafficManager::SendTelemetry, this, i, uint64_t(0));
  }
}

void TrafficManager::Transmit(Cls cls, int src, int dst, int burst, uint32_t seq, int size) {
  AppHeader h;
  h.cls = static_cast<uint8_t>(cls);
  h.src = static_cast<uint16_t>(src);
  h.dst = static_cast<uint16_t>(dst);
  h.burst = static_cast<uint32_t>(burst);
  h.seq = seq;
  h.tSendNs = Simulator::Now().GetNanoSeconds();
  Ptr<Packet> p = Create<Packet>(size - kAppHeaderBytes);
  p->AddHeader(h);
  const bool data = cls == Cls::Data;
  const Ipv4Address to = data ? m_book.ku[dst] : m_book.l[dst];
  Ptr<Socket> sock = data ? m_dataSock[src] : m_telSock[src];
  const int r = sock->SendTo(p, 0, InetSocketAddress(to, data ? kDataPort : kTelemetryPort));
  if (r < 0) {
    const bool noRoute = sock->GetErrno() == Socket::ERROR_NOROUTETOHOST || sock->GetErrno() == Socket::ERROR_NOTERROR;
    m_col.DroppedPacket(cls, src, dst, burst, seq, noRoute ? Drop::NoRoute : Drop::Other);
    if (data) ++m_dataSendFail;
    return;
  }
  m_col.Sent(cls, src, burst, static_cast<uint32_t>(size), h.tSendNs);
  if (!data) ++m_stepTx[StepOf(Simulator::Now().GetSeconds())];
}

void TrafficManager::SendData(size_t idx, uint64_t k) {
  const DataBurst& b = m_bursts[idx];
  Transmit(Cls::Data, b.ship, m_sc.nShips, b.burst, static_cast<uint32_t>(k), m_to.dataPktSize);
  if (k + 1 < b.packets) {
    const int64_t next = static_cast<int64_t>(std::llround((b.startS + double(k + 1) * b.gapS) * 1e9));
    Simulator::Schedule(NanoSeconds(std::max<int64_t>(0, next - Simulator::Now().GetNanoSeconds())),
                        &TrafficManager::SendData, this, idx, k + 1);
  }
}

void TrafficManager::SendTelemetry(size_t idx, uint64_t i) {
  const TelemetryRound& r = m_rounds[idx];
  const TelemetrySend& s = m_order[r.ship][i];
  Transmit(Cls::Telemetry, r.ship, s.dst, r.round, s.seq, m_to.telemetryBytes);
  if (i + 1 < r.packets) {
    const int64_t next = static_cast<int64_t>(std::llround((r.startS + double(i + 1) * r.gapS) * 1e9));
    Simulator::Schedule(NanoSeconds(std::max<int64_t>(0, next - Simulator::Now().GetNanoSeconds())),
                        &TrafficManager::SendTelemetry, this, idx, i + 1);
  }
}

void TrafficManager::OnRecv(TrafficManager* self, int node, Cls cls, Ptr<Socket> sock) {
  Address from;
  while (Ptr<Packet> p = sock->RecvFrom(from)) {
    const uint32_t size = p->GetSize();
    SocketIpTtlTag ttl;
    const int hops = p->RemovePacketTag(ttl) ? self->m_defaultTtl - static_cast<int>(ttl.GetTtl()) + 1 : 1;
    AppHeader h;
    if (size < static_cast<uint32_t>(kAppHeaderBytes)) continue;
    p->RemoveHeader(h);
    if (!h.valid || h.dst != node || h.cls != static_cast<uint8_t>(cls)) continue;  // not ours / misdelivered
    const int64_t now = Simulator::Now().GetNanoSeconds();
    if (self->m_col.Received(cls, h.src, node, static_cast<int>(h.burst), h.seq, size, hops, h.tSendNs, now) &&
        cls == Cls::Telemetry)
      ++self->m_stepRx[self->StepOf(double(now) / 1e9)];
  }
}

}  // namespace uavmesh
