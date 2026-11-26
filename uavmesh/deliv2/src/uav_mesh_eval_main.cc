// uav_mesh_eval (rewrite) - deliverable 2 entry point: scenario -> link budget -> radios/channels ->
// link dynamics -> internet/routing -> route audit. Traffic and measurement arrive in deliverable 3.
#include <chrono>
#include <iostream>

#include "ns3/core-module.h"
#include "link_dynamics.h"
#include "linkbudget.h"
#include "network_builder.h"
#include "params.h"
#include "routing_setup.h"
#include "scenario.h"

int main(int argc, char* argv[]) {
  using namespace uavmesh;
  try {
    FlagSet flags;
    flags.parse(std::vector<std::string>(argv + 1, argv + argc));
    ModelParams mp = modelParamsFromFlags(flags);
    const NetworkOptions opt = networkOptionsFromFlags(flags);
    const std::string out = flags.str("out");

    const Scenario sc = loadScenario(flags.str("dir"), mp.stepS, mp.nUav);
    printScenarioSummary(std::cout, sc);
    const auto budget = computeLinkBudget(sc, mp);
    printStartupMarginReport(std::cout, budget, mp);
    writeLinkBudgetCsv(out + "_linkbudget.csv", budget);

    ns3::RngSeedManager::SetRun(opt.run);
    const double simTime = opt.simTime > 0 ? opt.simTime : sc.nSteps * sc.stepS;
    RadioNetwork net = BuildRadioNetwork(sc, mp, opt);
    LinkDynamics dynamics(sc, mp, opt, net.nodes, net.lossL, net.lossKu, simTime);
    const AddressBook book = InstallInternet(net, opt);
    dynamics.Start();

    // Audit 60 s into every step (links have finished fading in; OLSR has converged).
    RoutingAudit audit(sc, mp, opt, net, book, out);
    for (int k = 0; k < sc.nSteps; ++k)
      if (k * sc.stepS + 60.0 < simTime) audit.ScheduleAt(k * sc.stepS + 60.0, k);

    ns3::Simulator::Stop(ns3::Seconds(simTime));
    ns3::Simulator::Run();
    ns3::Simulator::Destroy();

    audit.Report(std::cout);
    if (audit.Violations() && opt.assertRoutes) return 3;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FATAL: " << e.what() << "\n";
    return 1;
  }
}
