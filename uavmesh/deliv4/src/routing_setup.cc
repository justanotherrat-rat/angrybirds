#include "routing_setup.h"

#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <queue>
#include <set>
#include <sstream>

#include "ns3/aodv-helper.h"
#include "ns3/ipv4-list-routing.h"
#include "ns3/olsr-helper.h"
#include "ns3/olsr-routing-protocol.h"

namespace uavmesh {
using namespace ns3;

Ptr<olsr::RoutingProtocol> OlsrOf(Ptr<Node> node) {
  Ptr<Ipv4RoutingProtocol> rp = node->GetObject<Ipv4>()->GetRoutingProtocol();
  if (Ptr<Ipv4ListRouting> lr = DynamicCast<Ipv4ListRouting>(rp)) {
    int16_t prio;
    for (uint32_t i = 0; i < lr->GetNRoutingProtocols(); ++i)
      if (Ptr<olsr::RoutingProtocol> o = DynamicCast<olsr::RoutingProtocol>(lr->GetRoutingProtocol(i, prio))) return o;
    return nullptr;
  }
  return DynamicCast<olsr::RoutingProtocol>(rp);
}

namespace {

std::string Str(Ipv4Address a) {
  std::ostringstream os;
  os << a;
  return os.str();
}

}  // namespace

AddressBook InstallInternet(RadioNetwork& net, const NetworkOptions& opt) {
  const bool olsrMode = opt.routing == "olsr";
  OlsrHelper olsr;
  AodvHelper aodv;
  Ipv4StaticRoutingHelper staticH;
  Ipv4ListRoutingHelper list;
  InternetStackHelper internet;
  if (opt.pinDataKu) {
    if (olsrMode) {  // OLSR first; Ku-subnet packets find no OLSR entry and fall through to static
      list.Add(olsr, 10);
      list.Add(staticH, 0);
    } else {  // AODV would try to discover Ku routes, so the (Ku-only) static table must go first
      list.Add(staticH, 10);
      list.Add(aodv, 0);
    }
    internet.SetRoutingHelper(list);
  } else if (olsrMode) {
    internet.SetRoutingHelper(olsr);
  } else {
    internet.SetRoutingHelper(aodv);
  }
  internet.Install(net.nodes);

  Ipv4AddressHelper addr;
  addr.SetBase("10.1.1.0", "255.255.255.0");
  Ipv4InterfaceContainer ifL = addr.Assign(net.devL);
  addr.SetBase("10.1.2.0", "255.255.255.0");
  Ipv4InterfaceContainer ifKu = addr.Assign(net.devKu);

  AddressBook book;
  const uint32_t n = net.nodes.GetN();
  for (uint32_t i = 0; i < n; ++i) {
    Ptr<Ipv4> ip = net.nodes.Get(i)->GetObject<Ipv4>();
    book.l.push_back(ifL.GetAddress(i));
    book.ku.push_back(ifKu.GetAddress(i));
    const int32_t li = ip->GetInterfaceForDevice(net.devL.Get(i));
    const int32_t ki = ip->GetInterfaceForDevice(net.devKu.Get(i));
    if (li < 0 || ki < 0 || li == ki)
      throw std::runtime_error("node " + std::to_string(i) + ": cannot resolve L/Ku IPv4 interface indices");
    book.lIf.push_back(li);
    book.kuIf.push_back(ki);
    book.nodeOf[book.l[i]] = i;
    book.nodeOf[book.ku[i]] = i;
    book.isKuAddr[book.l[i]] = false;
    book.isKuAddr[book.ku[i]] = true;
  }

  if (opt.pinDataKu) {
    for (uint32_t i = 0; i < n; ++i) {
      Ptr<Node> node = net.nodes.Get(i);
      // Only OLSR can be told to ignore an interface; this works after Install because OLSR reads
      // its exclusions in DoInitialize (simulation start).
      if (olsrMode) {
        Ptr<olsr::RoutingProtocol> o = OlsrOf(node);
        if (!o) throw std::runtime_error("node " + std::to_string(i) + ": no OLSR agent found");
        o->SetInterfaceExclusions({book.kuIf[i]});
      }
      // Keep only the connected Ku subnet route in the static table: no blind one-hop L fallback.
      Ptr<Ipv4StaticRouting> sr = staticH.GetStaticRouting(node->GetObject<Ipv4>());
      if (!sr) throw std::runtime_error("node " + std::to_string(i) + ": no static routing table");
      for (int32_t r = static_cast<int32_t>(sr->GetNRoutes()) - 1; r >= 0; --r) {
        const Ipv4RoutingTableEntry e = sr->GetRoute(r);
        if (e.IsNetwork() && e.GetDestNetwork() == Ipv4Address("10.1.1.0")) sr->RemoveRoute(r);
      }
    }
  }
  if (olsrMode) {
    olsr.AssignStreams(net.nodes, 4000);
  } else {
    aodv.AssignStreams(net.nodes, 4000);
  }
  return book;
}

// ------------------------------------------------------------------------------------------ audit
RoutingAudit::RoutingAudit(const Scenario& sc, const ModelParams& mp, const NetworkOptions& opt,
                           RadioNetwork& net, const AddressBook& book, const std::string& outPrefix)
    : m_sc(sc), m_mp(mp), m_opt(opt), m_net(net), m_book(book), m_out(outPrefix) {}

void RoutingAudit::ScheduleAt(double tS, int step) {
  Simulator::Schedule(Seconds(tS), &RoutingAudit::Run, this, step);
}

void RoutingAudit::Run(int step) {
  const int n = m_sc.nNodes;
  const double now = Simulator::Now().GetSeconds();
  // L-band LoS graph of this step (UAV edges gated by useUav, exactly like LinkDynamics).
  std::vector<std::vector<int>> adj(n);
  for (const Edge& e : m_sc.edges) {
    if (e.step != step || e.band != Band::L) continue;
    if (!m_mp.useUav && (m_sc.isUav(e.i) || m_sc.isUav(e.j))) continue;
    adj[e.i].push_back(e.j);
    adj[e.j].push_back(e.i);
  }
  auto hopsFrom = [&](int s) {
    std::vector<int> d(n, -1);
    std::queue<int> q;
    d[s] = 0;
    q.push(s);
    while (!q.empty()) {
      const int u = q.front();
      q.pop();
      for (int v : adj[u])
        if (d[v] < 0) { d[v] = d[u] + 1; q.push(v); }
    }
    return d;
  };
  auto fail = [&](const std::string& what) {
    m_violations.push_back("t=" + std::to_string(static_cast<int>(now)) + "s step " + std::to_string(step) + ": " + what);
  };

  std::ofstream rf;
  if (m_opt.printRoutes) {
    rf.open(m_out + "_routes.txt", m_routesFileStarted ? std::ios::app : std::ios::trunc);
    m_routesFileStarted = true;
    rf << "===== t=" << now << " s, step " << step << ", " << m_opt.routing << " =====\n";
  }

  int pairsReachable = 0, pairsWithRoute = 0, multiHopRoutes = 0, multiHopExpected = 0;
  int kuChecked = 0, kuDirect = 0;
  double hopSum = 0;
  const bool olsrMode = m_opt.routing == "olsr";

  for (int node = 0; node < n; ++node) {
    std::map<Ipv4Address, olsr::RoutingTableEntry> table;
    if (olsrMode) {
      Ptr<olsr::RoutingProtocol> o = OlsrOf(m_net.nodes.Get(node));
      for (const auto& e : o->GetRoutingTableEntries()) table[e.destAddr] = e;
      if (m_opt.printRoutes) {
        rf << "node " << node << " (" << Str(m_book.l[node]) << ")\n";
        for (const auto& kv : table)
          rf << "  dest " << Str(kv.first) << " via " << Str(kv.second.nextAddr) << " if " << kv.second.interface
             << " hops " << kv.second.distance << "\n";
      }
      // R1 / R3: no route to a Ku address may use an L-band next hop; with the pin on, OLSR must not
      // carry Ku destinations at all. No route to an L address may use a Ku next hop.
      for (const auto& kv : table) {
        const Ipv4Address dest = kv.first, next = kv.second.nextAddr;
        if (!m_book.Known(dest)) continue;
        const bool destKu = m_book.isKuAddr.at(dest);
        const bool nextKu = m_book.Known(next) && m_book.isKuAddr.at(next);
        if (destKu && m_opt.pinDataKu)
          fail("node " + std::to_string(node) + " has an OLSR route to Ku address " + Str(dest));
        else if (destKu && !nextKu)
          fail("node " + std::to_string(node) + ": route to Ku address " + Str(dest) + " has L-band next hop " + Str(next));
        if (!destKu && (nextKu || kv.second.interface == m_book.kuIf[node]))
          fail("node " + std::to_string(node) + ": route to L address " + Str(dest) + " uses Ku (next hop " + Str(next) + ")");
      }
    }

    if (m_sc.isUav(node)) continue;  // telemetry sources are ships
    const std::vector<int> hop = hopsFrom(node);

    // Ku data: every ship must reach every UAV's Ku address directly out of its Ku device.
    for (int u = m_sc.nShips; u < n; ++u) {
      Ptr<Ipv4> ip = m_net.nodes.Get(node)->GetObject<Ipv4>();
      Ipv4Header h;
      h.SetDestination(m_book.ku[u]);
      Socket::SocketErrno err;
      Ptr<Ipv4Route> r = ip->GetRoutingProtocol()->RouteOutput(Create<Packet>(), h, nullptr, err);
      const bool direct = r && r->GetOutputDevice() == m_net.devKu.Get(node) &&
                          (r->GetGateway() == Ipv4Address::GetAny() || r->GetGateway() == m_book.ku[u]);
      ++kuChecked;
      kuDirect += direct;
      if (!direct && m_opt.pinDataKu)
        fail("ship " + std::to_string(node) + ": Ku address of UAV " + std::to_string(u) + " is not routed directly out of its Ku device");
    }

    // Telemetry: every destination the L-band LoS graph connects must have an OLSR route, and a
    // destination that is not a direct neighbour must be reached over more than one hop.
    if (!olsrMode) continue;  // AODV builds routes on demand; its tables are not audited here
    for (int d = 0; d < n; ++d) {
      if (d == node || hop[d] < 0) continue;
      ++pairsReachable;
      if (hop[d] >= 2) ++multiHopExpected;
      auto it = table.find(m_book.l[d]);
      if (it == table.end()) {
        fail("ship " + std::to_string(node) + ": no route to L address of node " + std::to_string(d) +
             " although the LoS graph connects them in " + std::to_string(hop[d]) + " hop(s)");
        continue;
      }
      ++pairsWithRoute;
      hopSum += it->second.distance;
      if (it->second.distance >= 2) ++multiHopRoutes;
      if (hop[d] >= 2 && it->second.distance < 2)
        fail("ship " + std::to_string(node) + ": route to node " + std::to_string(d) + " is 1 hop but the LoS graph has no direct link");
      auto nh = m_book.nodeOf.find(it->second.nextAddr);
      if (nh == m_book.nodeOf.end() ||
          std::find(adj[node].begin(), adj[node].end(), nh->second) == adj[node].end())
        fail("ship " + std::to_string(node) + ": next hop " + Str(it->second.nextAddr) + " towards node " + std::to_string(d) +
             " is not an L-band LoS neighbour");
    }
  }

  std::ostringstream os;
  os << "[routing] t=" << now << " s step " << step << ": ";
  if (olsrMode)
    os << pairsWithRoute << "/" << pairsReachable << " reachable ship->node L routes present, " << multiHopRoutes
       << " multi-hop (graph expects " << multiHopExpected << "), mean hops " << std::fixed << std::setprecision(3)
       << (pairsWithRoute ? hopSum / pairsWithRoute : 0.0) << "; ";
  else
    os << "AODV: L routes not audited (tables are on-demand; needs traffic); ";
  os << kuDirect << "/" << kuChecked << " ship->UAV Ku addresses routed directly out of the Ku device";
  m_summary.push_back(os.str());
}

void RoutingAudit::Report(std::ostream& os) const {
  for (const auto& s : m_summary) os << s << "\n";
  if (m_violations.empty()) {
    if (m_opt.routing == "olsr")
      os << "[routing] audit OK: no route to a Ku address uses an L-band next hop; no L route uses Ku; every "
            "LoS-reachable telemetry destination has a route over LoS neighbours\n";
    else
      os << "[routing] AODV: Ku-direct check passed; L-route checks NOT performed (deferred to deliverable 3)\n";
  } else {
    os << "[routing] AUDIT FAILED: " << m_violations.size() << " violation(s)\n";
    const size_t shown = std::min<size_t>(m_violations.size(), 20);
    for (size_t i = 0; i < shown; ++i) os << "[routing]   " << m_violations[i] << "\n";
    if (m_violations.size() > shown) os << "[routing]   ... " << m_violations.size() - shown << " more\n";
  }
}

}  // namespace uavmesh
