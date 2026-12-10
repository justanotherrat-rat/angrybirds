// Offline link budget for every LoS edge at every step (Section 6, "Link-budget report").
#pragma once
#include <iosfwd>
#include <string>
#include <vector>

#include "params.h"
#include "scenario.h"

namespace uavmesh {

struct LinkBudgetRow {
  int step = 0, i = 0, j = 0;
  Band band = Band::L;
  double distKm = 0, h1M = 0, h2M = 0;
  double fsplDb = 0;      // FSPL at the direct-ray length
  double twoRayDb = 0;    // total two-ray path loss (FSPL minus interference term)
  double pointLossDb = 0; // mean pointing loss, both ends (0 on L)
  double rxDbm = 0;       // worse of the two directions
  double snrDb = 0;
  double outageProb = 0;
  double requiredSnrDb = 0;
  double marginDb = 0;    // snrDb - requiredSnrDb
  bool touchesUav = false;  // either endpoint is a UAV (selects the fading K-factor)
};

std::vector<LinkBudgetRow> computeLinkBudget(const Scenario& sc, const ModelParams& mp);

// Columns and order are parsed by run_replications.py / evaluate_objectives.py: do not change.
void writeLinkBudgetCsv(const std::string& path, const std::vector<LinkBudgetRow>& rows);

struct MarginReport {
  int links = 0, negativeMargin = 0, belowRxMin = 0;
};
// Step-0 start-up report: mean SNR, required SNR, margin per LoS link; loud on negative margin.
MarginReport printStartupMarginReport(std::ostream& os, const std::vector<LinkBudgetRow>& rows,
                                      const ModelParams& mp);

}  // namespace uavmesh
