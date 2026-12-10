// uav_mesh_eval (rewrite): scenario -> rate planner / link budget -> radios and channels -> link dynamics ->
// routing + route audit -> traffic (Ku bursts, L telemetry) -> measurement, loss attribution, ETX -> outputs.
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <queue>

#include "ns3/core-module.h"
#include "link_dynamics.h"
#include "linkbudget.h"
#include "network_builder.h"
#include "params.h"
#include "rate_planner.h"
#include "drop_probes.h"
#include "mac_tracer.h"
#include "measurement.h"
#include "results.h"
#include "routing_setup.h"
#include "scenario.h"
#include "traffic.h"
#include "traffic_plan.h"

namespace {
// Mean number of L-band hops from a ship to every other node at step 0 of the LoS graph (BFS), for the capacity check.
double MeanLHops(const uavmesh::Scenario& sc, bool useUav) {
  std::vector<std::vector<int>> adj(sc.nNodes);
  for (const auto& e : sc.edges) {
    if (e.step != 0 || e.band != uavmesh::Band::L) continue;
    if (!useUav && (sc.isUav(e.i) || sc.isUav(e.j))) continue;
    adj[e.i].push_back(e.j);
    adj[e.j].push_back(e.i);
  }
  double sum = 0;
  int n = 0;
  for (int s = 0; s < sc.nShips; ++s) {
    std::vector<int> d(sc.nNodes, -1);
    std::queue<int> q;
    d[s] = 0;
    q.push(s);
    while (!q.empty()) {
      const int u = q.front();
      q.pop();
      for (int v : adj[u]) if (d[v] < 0) { d[v] = d[u] + 1; q.push(v); }
    }
    for (int v = 0; v < sc.nNodes; ++v) if (v != s && d[v] > 0) { sum += d[v]; ++n; }
  }
  return n ? sum / n : 1.0;
}
}  // namespace

int main(int argc, char* argv[]) {
  using namespace uavmesh;
  const auto wallStart = std::chrono::steady_clock::now();
  const std::string startUtc = IsoUtcNow();
  try {
    FlagSet flags;
    flags.parse(std::vector<std::string>(argv + 1, argv + argc));
    ModelParams mp = modelParamsFromFlags(flags);
    const NetworkOptions opt = networkOptionsFromFlags(flags);
    const std::string out = flags.str("out");

    const Scenario sc = loadScenario(flags.str("dir"), mp.stepS, mp.nUav);
    printScenarioSummary(std::cout, sc);
    // Rate planner: resolve --modeL=auto / --modeKu=auto from the scenario, then report estimates.
    const auto provisional = computeLinkBudget(sc, mp);
    const BandPlan lPlan = planBand(provisional, mp, Band::L, opt.rateOutageTarget);
    const BandPlan kuPlan = planBand(provisional, mp, Band::Ku, opt.rateOutageTarget);
    const ModelParams mpPre = mp;  // before auto modes are applied (the sweep re-picks them)
    applyAutoMode(mp.L, lPlan);
    applyAutoMode(mp.Ku, kuPlan);
    const auto budget = computeLinkBudget(sc, mp);  // with the final required SNR per band
    printStartupMarginReport(std::cout, budget, mp);
    {
      PlanTraffic pt;
      pt.telemetryBytes = static_cast<int>(flags.integer("telemetryBytes"));
      pt.telemetryBurstPkts = static_cast<int>(flags.integer("telemetryBurstPkts"));
      pt.telemetryGapUs = flags.num("telemetryPktGapUs");
      pt.dataPktSize = static_cast<int>(flags.integer("dataPktSize"));
      pt.dataOfferedMbps = flags.isUnset("dataBurstRateMbps") ? pt.dataPktSize * 8.0 / (flags.num("dataPktGapMs") * 1000.0)
                                                              : flags.num("dataBurstRateMbps");
      pt.rtscts = opt.rtscts;
      pt.adaptive = opt.rateAdapt == "ideal";
      printPlanReport(std::cout, sc, mp, lPlan, kuPlan, estimateKu(sc, mp, kuPlan, pt), estimateL(sc, mp, lPlan, pt), pt, opt);
      for (Band b : {Band::L, Band::Ku}) {
        LinkBudgetRow w;
        const double need = minTargetAllLinksUsable(provisional, mp, b, &w);
        if (need > 0)
          std::cout << "[plan]   " << bandName(b) << ": every link is usable at its lowest mode from --rateOutageTarget >= " << need
                    << " (set by " << w.i << "-" << w.j << " at step " << w.step << ", SNR " << w.snrDb << " dB)\n";
      }
      printTargetSweep(std::cout, sweepTargets(sc, mpPre, provisional, pt, opt,
                                               {0.001, 0.005, 0.01, 0.02, 0.03, 0.05, 0.075, 0.1, 0.12, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5}), opt);
      writePlanCsv(out + "_plan.csv", provisional, mp, opt.rateOutageTarget);
      std::cout << "[plan] per-link outage at every mode -> " << out << "_plan.csv\n";
    }
    writeLinkBudgetCsv(out + "_linkbudget.csv", budget);

    ns3::RngSeedManager::SetRun(opt.run);
    const double simTime = opt.simTime > 0 ? opt.simTime : sc.nSteps * sc.stepS;
    // ns-3 holds only 3 packets per neighbour while ARP resolves, so the first packets of a burst after an idle
    // period (ARP entries live 120 s, bursts are minutes apart) are dropped; they are counted as ip_drop.
    ns3::Config::SetDefault("ns3::ArpCache::PendingQueueSize", ns3::UintegerValue(static_cast<uint32_t>(flags.integer("arpQueue"))));
    RadioNetwork net = BuildRadioNetwork(sc, mp, opt);
    LinkDynamics dynamics(sc, mp, opt, net.nodes, net.lossL, net.lossKu, simTime);
    const AddressBook book = InstallInternet(net, opt);
    dynamics.Start();

    // Audit 60 s into every step (links have finished fading in; OLSR has converged).
    RoutingAudit audit(sc, mp, opt, net, book, out);
    for (int k = 0; k < sc.nSteps; ++k)
      if (k * sc.stepS + 60.0 < simTime) audit.ScheduleAt(k * sc.stepS + 60.0, k);

    // Traffic, measurement, loss attribution, MAC / ETX tracing.
    const TrafficOptions to = trafficOptionsFromFlags(flags);
    Collector col(sc.nShips);
    TrafficManager traffic(sc, opt, to, net, book, col, simTime);
    traffic.Install();
    MacTracer mac(sc, opt, net, book);
    mac.Connect();
    std::unique_ptr<DropProbes> probes;
    if (to.lossAttribution) {
      probes = std::make_unique<DropProbes>(sc, net, book, col);
      probes->Connect();
    }
    if (mac.EtxEnabled())
      for (int k = 0; k < sc.nSteps; ++k)
        if (k * sc.stepS + 60.0 < simTime) ns3::Simulator::Schedule(ns3::Seconds(k * sc.stepS + 60.0), &MacTracer::SampleRoutes, &mac);

    {  // start-up capacity check and schedule sanity
      std::vector<std::pair<double, double>> kuIv, lIv;
      for (const auto& b : traffic.Bursts()) kuIv.push_back({b.startS, b.lastSendS()});
      for (const auto& r : traffic.Rounds()) lIv.push_back({r.startS, r.lastSendS()});
      CapacityInput ci;
      ci.ku = &kuPlan; ci.l = &lPlan;
      ci.adaptive = opt.rateAdapt == "ideal";
      ci.kuOverlap = maxConcurrent(kuIv);
      ci.lOverlap = maxConcurrent(lIv);
      ci.kuPaceMbps = to.dataBurstRateMbps > 0 ? to.dataBurstRateMbps : to.dataPktSize * 8.0 / (to.dataPktGapMs * 1000.0);
      ci.lPaceMbps = to.telemetryBytes * 8.0 / to.telemetryPktGapUs;
      ci.meanHopsL = MeanLHops(sc, mp.useUav);
      PrintCapacityCheck(std::cout, mp, to, opt.rtscts, ci);
      std::cout << "[traffic] " << traffic.Bursts().size() << " Ku burst(s) of " << dataPacketsPerBurst(to) << " x " << to.dataPktSize
                << " B offered, " << traffic.Rounds().size() << " telemetry round(s) of " << (sc.nNodes - 1) * to.telemetryBurstPkts
                << " x " << to.telemetryBytes << " B (" << to.telemetryOrder << " order), simTime " << simTime << " s\n";
      int minBursts = 1 << 30;
      for (int s = 0; s < sc.nShips; ++s) {
        int n = 0;
        for (const auto& b : traffic.Bursts()) n += b.ship == s;
        minBursts = std::min(minBursts, n);
      }
      if (minBursts < 3)
        std::cout << "[traffic] WARNING: only " << minBursts << " Ku burst(s) per ship fit in simTime; objective runs need >= 3 "
                  << "(raise --simTime or lower --dataPeriodMin)\n";
    }

    ns3::Simulator::Stop(ns3::Seconds(simTime));
    ns3::Simulator::Run();
    const uint64_t queuedAtEnd = mac.QueuedMpdusNow();
    ns3::Simulator::Destroy();

    // ---- outputs
    col.WriteTelemetryCsv(out + "_telemetry.csv");
    col.WriteFlowCsv(out + "_datatransfer.csv", Cls::Data);
    col.WriteFlowCsv(out + "_lthroughput.csv", Cls::Telemetry);
    col.WriteLatencyCsv(out + "_latency.csv");
    col.WriteDropsCsv(out + "_drops.csv");
    WriteStepsCsv(out + "_steps.csv", sc, mp, to, traffic.StepTelemetryTx(), traffic.StepTelemetryRx(), simTime);
    mac.WriteMacCsv(out + "_mac.csv");
    if (mac.EtxEnabled()) mac.WriteEtxCsvs(out + "_linketx.csv", out + "_etx.csv");
    if (probes) probes->WritePhyCsv(out + "_phy.csv");
    RunInfo info;
    info.args.assign(argv, argv + argc);
    info.parameters = flags.resolved();
    info.simTimeS = simTime;
    info.wallClockS = std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart).count();
    info.startUtc = startUtc;
    info.ns3Commit = GitCommit(".");
    info.programCommit = std::getenv("UAVMESH_COMMIT") ? std::getenv("UAVMESH_COMMIT") : "unknown";
    info.run = opt.run;
    WriteMetaJson(out + "_meta.json", sc, info);

    audit.Report(std::cout);
    MacSummary ms;
    ms.failL = mac.FailedAttempts(0); ms.failKu = mac.FailedAttempts(1);
    ms.dropL = mac.RetryDrops(0); ms.dropKu = mac.RetryDrops(1);
    ms.traceOk = mac.FailTraceOk();
    ms.queuedAtEnd = queuedAtEnd;
    PrintSummary(std::cout, mp, opt, col, ms, traffic.DataSendFailures(), out, sc, mac.EtxEnabled(), probes != nullptr);
    if (audit.Violations() && opt.assertRoutes) return 3;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FATAL: " << e.what() << "\n";
    return 1;
  }
}
