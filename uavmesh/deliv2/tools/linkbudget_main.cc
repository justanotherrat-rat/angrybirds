// Standalone driver for deliverable 1: load scenario, validate, print summary,
// write <out>_linkbudget.csv and the step-0 margin report. No ns-3 required.
#include <iostream>

#include "linkbudget.h"
#include "params.h"
#include "scenario.h"

int main(int argc, char** argv) {
  using namespace uavmesh;
  try {
    FlagSet flags;
    flags.parse(std::vector<std::string>(argv + 1, argv + argc));
    const ModelParams mp = modelParamsFromFlags(flags);
    const Scenario sc = loadScenario(flags.str("dir"), mp.stepS, mp.nUav);
    printScenarioSummary(std::cout, sc);
    const auto rows = computeLinkBudget(sc, mp);
    const MarginReport rep = printStartupMarginReport(std::cout, rows, mp);
    const std::string path = flags.str("out") + "_linkbudget.csv";
    writeLinkBudgetCsv(path, rows);
    std::cout << "[linkbudget] wrote " << rows.size() << " rows -> " << path << "\n";
    return rep.negativeMargin ? 2 : 0;  // non-zero so scripts notice dead links
  } catch (const std::exception& e) {
    std::cerr << "FATAL: " << e.what() << "\n";
    return 1;
  }
}
