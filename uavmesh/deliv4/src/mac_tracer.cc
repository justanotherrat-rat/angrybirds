#include "mac_tracer.h"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>

#include "ns3/wifi-mpdu.h"
#include "ns3/wifi-psdu.h"

namespace uavmesh {
using namespace ns3;

namespace {
int NodeFromContext(const std::string& ctx) {
  const auto at = ctx.find("NodeList/");
  return at == std::string::npos ? -1 : std::stoi(ctx.substr(at + 9));
}
int BandFromContext(const std::string& ctx) {
  const auto at = ctx.find("DeviceList/");
  return at == std::string::npos ? 0 : (std::stoi(ctx.substr(at + 11)) == 0 ? 0 : 1);
}
std::ofstream openOut(const std::string& path) {
  const std::filesystem::path p(path);
  if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
  return std::ofstream(path, std::ios::binary);
}
}  // namespace

MacTracer::MacTracer(const Scenario& sc, const NetworkOptions& opt, RadioNetwork& net, const AddressBook& book)
    : m_sc(sc), m_opt(opt), m_net(net), m_book(book) {
  for (int n = 0; n < sc.nNodes; ++n) {
    m_macNode[Mac48Address::ConvertFrom(net.devL.Get(n)->GetAddress())] = n;
    m_macNode[Mac48Address::ConvertFrom(net.devKu.Get(n)->GetAddress())] = n;
  }
}

void MacTracer::Connect() {
  m_failOk = Config::ConnectFailSafe("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/RemoteStationManager/MacTxDataFailed",
                                     MakeBoundCallback(&MacTracer::OnFail, this)) &&
             Config::ConnectFailSafe("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/RemoteStationManager/MacTxFinalDataFailed",
                                     MakeBoundCallback(&MacTracer::OnFinalFail, this));
  const bool ack = Config::ConnectFailSafe("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Mac/AckedMpdu",
                                           MakeBoundCallback(&MacTracer::OnAcked, this));
  const bool tx = Config::ConnectFailSafe("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phys/*/PhyTxPsduBegin",
                                          MakeBoundCallback(&MacTracer::OnTxPsdu, this)) ||
                  Config::ConnectFailSafe("/NodeList/*/DeviceList/*/$ns3::WifiNetDevice/Phy/PhyTxPsduBegin",
                                          MakeBoundCallback(&MacTracer::OnTxPsdu, this));
  m_etxOk = ack && tx && m_opt.routing == "olsr";
}

void MacTracer::OnFail(MacTracer* self, std::string ctx, Mac48Address) { self->m_fail[BandFromContext(ctx)]++; }
void MacTracer::OnFinalFail(MacTracer* self, std::string ctx, Mac48Address) { self->m_drop[BandFromContext(ctx)]++; }

// Attempts: every transmission of a unicast DATA frame, retries included, every MPDU of an A-MPDU.
// ACKs, management and broadcast (OLSR hellos) are excluded.
void MacTracer::OnTxPsdu(MacTracer* self, std::string ctx, WifiConstPsduMap psduMap, WifiTxVector, double) {
  const int tx = NodeFromContext(ctx), band = BandFromContext(ctx);
  for (const auto& kv : psduMap) {
    const Ptr<const WifiPsdu>& psdu = kv.second;
    if (!psdu->GetHeader(0).IsData() || psdu->GetAddr1().IsGroup()) continue;
    const auto it = self->m_macNode.find(psdu->GetAddr1());
    if (it != self->m_macNode.end()) self->m_link[LinkKey{tx, it->second, band}].attempts += psdu->GetNMpdus();
  }
}

void MacTracer::OnAcked(MacTracer* self, std::string ctx, Ptr<const WifiMpdu> mpdu) {
  const Mac48Address rx = mpdu->GetHeader().GetAddr1();
  const auto it = self->m_macNode.find(rx);
  if (!rx.IsGroup() && it != self->m_macNode.end())
    self->m_link[LinkKey{NodeFromContext(ctx), it->second, BandFromContext(ctx)}].acked++;
}

// Follow the OLSR next-hop chain from `src` towards `target`. With no OLSR entry at the source the packet
// leaves over the directly-connected route: one MAC hop straight to the destination (the pinned Ku path).
void MacTracer::WalkRoute(int src, Ipv4Address target, const std::string& cls) {
  RouteSample rs{src, m_book.nodeOf.at(target), cls, {}, false};
  int cur = src;
  for (int hop = 0; hop < 12 && cur != rs.dst; ++hop) {
    int next = -1;
    int band = m_book.isKuAddr.at(target) ? 1 : 0;
    if (Ptr<olsr::RoutingProtocol> o = OlsrOf(m_net.nodes.Get(cur))) {
      for (const auto& e : o->GetRoutingTableEntries()) {
        if (e.destAddr != target) continue;
        const auto it = m_book.nodeOf.find(e.nextAddr);
        if (it != m_book.nodeOf.end()) {
          next = it->second;
          band = m_book.isKuAddr.at(e.nextAddr) ? 1 : 0;
        }
        break;
      }
    }
    if (next < 0) {
      if (hop > 0) break;  // a relay without a route: the packet would be dropped there
      next = rs.dst;
    }
    rs.path.push_back(LinkKey{cur, next, band});
    cur = next;
  }
  rs.noRoute = cur != rs.dst;
  m_routes.push_back(rs);
}

void MacTracer::SampleRoutes() {
  if (!m_etxOk) return;
  for (int s = 0; s < m_sc.nShips; ++s) {
    for (int d = 0; d < m_sc.nNodes; ++d)
      if (d != s) WalkRoute(s, m_book.l[d], "telemetry");
    WalkRoute(s, m_book.ku[m_sc.nShips], "data");
  }
}

uint64_t MacTracer::QueuedMpdusNow() const {
  uint64_t n = 0;
  for (const NetDeviceContainer* devs : {&m_net.devL, &m_net.devKu})
    for (uint32_t i = 0; i < devs->GetN(); ++i) {
      Ptr<WifiNetDevice> d = DynamicCast<WifiNetDevice>(devs->Get(i));
      if (!d) continue;
      for (AcIndex ac : {AC_BE, AC_BK, AC_VI, AC_VO}) {
        Ptr<WifiMacQueue> q = d->GetMac()->GetTxopQueue(ac);
        if (q) n += q->GetNPackets();
      }
    }
  return n;
}

void MacTracer::WriteMacCsv(const std::string& path) const {
  std::ofstream f = openOut(path);
  f << "band,failed_attempts,frames_dropped_after_retries,trace_connected\n"
    << "L," << m_fail[0] << "," << m_drop[0] << "," << m_failOk << "\n"
    << "Ku," << m_fail[1] << "," << m_drop[1] << "," << m_failOk << "\n";
}

void MacTracer::WriteEtxCsvs(const std::string& linkPath, const std::string& routePath) const {
  if (!m_etxOk) return;
  const double inf = std::numeric_limits<double>::infinity();
  std::ofstream lk = openOut(linkPath);
  lk << "tx,rx,band,attempts,acked,etx\n";
  for (const auto& kv : m_link)
    lk << kv.first.tx << "," << kv.first.rx << "," << (kv.first.band ? "Ku" : "L") << "," << kv.second.attempts << ","
       << kv.second.acked << "," << std::fixed << std::setprecision(4)
       << (kv.second.acked ? double(kv.second.attempts) / double(kv.second.acked) : inf) << "\n";

  struct Agg { double sum = 0, hops = 0; int measured = 0, noRoute = 0, unmeasured = 0; };
  std::map<std::tuple<int, int, std::string>, Agg> agg;
  for (const RouteSample& r : m_routes) {
    Agg& a = agg[std::make_tuple(r.src, r.dst, r.cls)];
    if (r.noRoute) { a.noRoute++; continue; }
    double etx = 0;
    bool ok = true;
    for (const LinkKey& l : r.path) {
      const auto it = m_link.find(l);
      if (it == m_link.end() || it->second.attempts == 0) { ok = false; break; }  // never measured: reported, never guessed
      etx += it->second.acked ? double(it->second.attempts) / double(it->second.acked) : inf;
    }
    if (!ok) { a.unmeasured++; continue; }
    a.measured++;
    a.sum += etx;
    a.hops += double(r.path.size());
  }
  std::ofstream ef = openOut(routePath);
  ef << "src,dst,class,hops,samples,no_route_samples,unmeasured_samples,route_etx\n";
  for (const auto& kv : agg) {
    const Agg& a = kv.second;
    const double v = a.measured ? a.sum / a.measured : (a.noRoute ? inf : std::nan(""));
    ef << std::get<0>(kv.first) << "," << std::get<1>(kv.first) << "," << std::get<2>(kv.first) << "," << std::fixed
       << std::setprecision(3) << (a.measured ? a.hops / a.measured : 0.0) << "," << a.measured << "," << a.noRoute << ","
       << a.unmeasured << "," << std::setprecision(4) << v << "\n";
  }
}

}  // namespace uavmesh
