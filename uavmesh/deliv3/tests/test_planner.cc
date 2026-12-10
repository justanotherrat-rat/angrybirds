// Rate planner tests.
#include <cmath>

#include "propagation.h"
#include "rate_planner.h"
#include "testing.h"

using namespace uavmesh;

TEST(planner_phy_rates_match_the_standards) {
  CHECK_NEAR(phyRateMbps("80211ac", 0, 20), 6.5, 1e-9);
  CHECK_NEAR(phyRateMbps("80211ac", 3, 40), 54.0, 1e-9);
  CHECK_NEAR(phyRateMbps("80211ac", 7, 80), 292.5, 1e-9);
  CHECK_NEAR(phyRateMbps("80211ac", 7, 160), 585.0, 1e-9);
  CHECK_NEAR(phyRateMbps("80211ac", 9, 160), 780.0, 1e-9);
  CHECK_NEAR(phyRateMbps("80211n", 7, 40), 135.0, 1e-9);
  CHECK_NEAR(phyRateMbps("80211n", 7, 20), 65.0, 1e-9);
  CHECK_NEAR(phyRateMbps("80211ax", 0, 20), 8.6, 0.05);
  CHECK_NEAR(phyRateMbps("80211ax", 11, 20), 143.4, 0.1);
  CHECK_THROWS_WITH(phyRateMbps("80211ac", 9, 20), "MCS9");
  CHECK_THROWS_WITH(phyRateMbps("80211n", 3, 80), "20/40");
  CHECK_THROWS_WITH(phyRateMbps("80211ac", 10, 20), "out of range");
}

TEST(planner_mode_tables_are_ascending_and_named_like_ns3) {
  for (const char* st : {"80211n", "80211ac", "80211ax"})
    for (int w : {20, 40}) {
      const auto t = modeTable(st, w);
      for (size_t k = 1; k < t.size(); ++k) CHECK(t[k].rateMbps > t[k - 1].rateMbps && t[k].reqSnrDb >= t[k - 1].reqSnrDb);
    }
  CHECK(modeTable("80211ac", 20).size() == 9 && modeTable("80211ac", 40).size() == 10);
  CHECK(modeTable("80211ac", 80)[7].mode == "VhtMcs7" && modeTable("80211n", 20)[3].mode == "HtMcs3");
  const auto leg = modeTable("80211a", 20);
  CHECK(leg.size() == 8 && leg[0].mode == "OfdmRate6Mbps" && leg[0].reqSnrDb == 5.0 && leg[7].mode == "OfdmRate54Mbps");
  CHECK_THROWS_WITH(modeTable("80211a", 40), "20 MHz only");
}

TEST(planner_airtime_is_sane) {
  // legacy 6 Mbps, 1024 B payload: a few Mbps of MAC throughput
  const double a = 1024 * 8.0 / frameAirtimeUs("80211a", 6.0, 1024, false);
  CHECK(a > 4.0 && a < 6.0);
  // very high PHY rates are dominated by fixed overhead; RTS/CTS lowers throughput further
  const double plain = 2200 * 8.0 / frameAirtimeUs("80211ac", 585.0, 2200, false);
  const double rts = 2200 * 8.0 / frameAirtimeUs("80211ac", 585.0, 2200, true);
  CHECK(plain > 50 && plain < 150 && rts < plain && rts > 30);
  CHECK(frameAirtimeUs("80211ac", 6.5, 1000, false) > frameAirtimeUs("80211ac", 65.0, 1000, false));
}

namespace {
LinkBudgetRow row(int step, int i, int j, Band b, double snr, bool uav = false) {
  LinkBudgetRow r;
  r.step = step; r.i = i; r.j = j; r.band = b; r.snrDb = snr; r.touchesUav = uav;
  return r;
}
ModelParams acParams(int widthL = 20) {
  FlagSet f;
  f.parse({"--stdL=80211ac", "--widthL=" + std::to_string(widthL), "--modeL=auto", "--stdKu=80211ac", "--widthKu=160", "--modeKu=auto"});
  return modelParamsFromFlags(f);
}
}  // namespace

TEST(planner_best_entry_respects_the_outage_target) {
  const ModelParams mp = acParams();
  const double target = 0.01;
  for (double snr : {6.0, 10.7, 15.0, 22.0, 34.0}) {
    const BandPlan p = planBand({row(0, 0, 1, Band::L, snr)}, mp, Band::L, target);
    const int e = p.links[0].bestEntry;
    const double m = prop::nakagamiM(mp.kShipShipDb);
    if (e < 0) { CHECK(prop::fadingOutageProb(snr, p.table[0].reqSnrDb, m) > target); continue; }  // unusable: even the lowest fails
    CHECK(prop::fadingOutageProb(snr, p.table[e].reqSnrDb, m) <= target);
    if (e + 1 < static_cast<int>(p.table.size())) CHECK(prop::fadingOutageProb(snr, p.table[e + 1].reqSnrDb, m) > target);
  }
  // more SNR never lowers the chosen entry
  int prev = -1;
  for (double snr = 0; snr <= 45; snr += 1.0) {
    const int e = planBand({row(0, 0, 1, Band::L, snr)}, mp, Band::L, target).links[0].bestEntry;
    CHECK(e >= prev);
    prev = e;
  }
  // a tighter target can only lower the entry
  CHECK(planBand({row(0, 0, 1, Band::L, 12.0)}, mp, Band::L, 1e-4).links[0].bestEntry <=
        planBand({row(0, 0, 1, Band::L, 12.0)}, mp, Band::L, 0.1).links[0].bestEntry);
}

TEST(planner_fixed_mode_is_set_by_the_weakest_link_and_auto_applies_it) {
  ModelParams mp = acParams();
  const std::vector<LinkBudgetRow> rows = {row(0, 0, 1, Band::L, 40.0), row(0, 1, 2, Band::L, 14.0), row(1, 0, 5, Band::L, 11.0, true),
                                           row(0, 1, 5, Band::Ku, 60.0, true)};
  const BandPlan l = planBand(rows, mp, Band::L, 0.01);
  CHECK(l.links.size() == 3);  // the Ku row is ignored for the L plan
  CHECK(l.limiting.i == 0 && l.limiting.j == 5 && l.limiting.step == 1);
  CHECK(l.fixedEntry == l.links[2].bestEntry && !l.anyUnusable);
  applyAutoMode(mp.L, l);
  CHECK(!mp.L.autoMode && mp.L.mode == l.table[l.fixedEntry].mode && mp.L.reqSnrDb == l.table[l.fixedEntry].reqSnrDb);
  CHECK(mp.L.reqSnrSource.find("rate planner") != std::string::npos);
  // an unusable link: fixed entry falls back to the lowest mode and the plan says so
  const BandPlan bad = planBand({row(0, 0, 1, Band::L, 1.0), row(0, 1, 2, Band::L, 30.0)}, mp, Band::L, 0.01);
  CHECK(bad.anyUnusable && bad.fixedEntry == 0 && bad.links[0].bestEntry == -1 && bad.links[0].rateMbps == 0);
  // no auto request -> untouched
  ModelParams fixed = acParams();
  fixed.Ku.autoMode = false; fixed.Ku.mode = "VhtMcs7";
  applyAutoMode(fixed.Ku, planBand(rows, fixed, Band::Ku, 0.01));
  CHECK(fixed.Ku.mode == "VhtMcs7");
}

TEST(planner_on_the_reference_dataset) {
  const Scenario sc = loadScenario("tests/data/reference", 300.0, 1);
  ModelParams mp = acParams(20);
  const auto rows = computeLinkBudget(sc, mp);
  const BandPlan l = planBand(rows, mp, Band::L, 0.01);
  CHECK(l.limiting.i == 0 && l.limiting.j == 5);  // ship 0 - UAV (44.6 km) limits the whole L band
  CHECK(l.fixedEntry == 0 && !l.anyUnusable);      // at 20 MHz only the lowest mode is safe on that link
  const BandPlan ku = planBand(rows, mp, Band::Ku, 0.01);
  CHECK(ku.fixedEntry >= 8);                        // Ku links are strong: near the top of the table

  // Estimates: Ku, 160 MHz VhtMcs7, 2200 B, RTS/CTS on, 40 Mbps offered
  mp.Ku.mode = "VhtMcs7";
  PlanTraffic t;
  t.dataPktSize = 2200; t.dataOfferedMbps = 40.0; t.rtscts = true;
  const auto kuEst = estimateKu(sc, mp, ku, t);
  for (const auto& e : kuEst) CHECK(e.minMbps > 40.0 && e.minMbps < 200.0);
  // L, 40 MHz VhtMcs3 fixed: ships 0 and 4 (only neighbour is the UAV) cannot sustain it -> estimate 0
  ModelParams mp40 = acParams(40);
  mp40.L.autoMode = false; mp40.L.mode = "VhtMcs3";
  const auto rows40 = computeLinkBudget(sc, mp40);
  const BandPlan l40 = planBand(rows40, mp40, Band::L, 0.01);
  PlanTraffic lt;
  lt.telemetryBytes = 2200; lt.telemetryBurstPkts = 20; lt.telemetryGapUs = 3000; lt.rtscts = true;
  const auto fixedEst = estimateL(sc, mp40, l40, lt);
  CHECK(fixedEst[0].minMbps == 0.0 && fixedEst[4].minMbps == 0.0);  // their only neighbour is the UAV
  CHECK(fixedEst[1].minMbps > 0.0 && fixedEst[1].unusableDests >= 1);  // ship 1 still delivers to the others
  // with per-link adaptation the same scenario is estimated to carry traffic from every ship
  lt.adaptive = true;
  const auto adEst = estimateL(sc, mp40, l40, lt);
  CHECK(adEst[0].minMbps == 0.0);  // at 40 MHz ship 0's 44.6 km link (7.7 dB SNR) cannot meet the 1% target even at MCS0
  for (int s = 1; s < sc.nShips; ++s) CHECK(adEst[s].minMbps > 0.5);
  // at 20 MHz the same link is usable at MCS0, so adaptive rates carry traffic from every ship
  ModelParams mp20 = acParams(20);
  mp20.L.autoMode = false; mp20.L.mode = "VhtMcs0";
  const BandPlan l20 = planBand(computeLinkBudget(sc, mp20), mp20, Band::L, 0.01);
  PlanTraffic t20 = lt; t20.adaptive = true; t20.telemetryGapUs = 10000;
  for (const auto& e : estimateL(sc, mp20, l20, t20)) CHECK(e.minMbps > 0.5);
  // and adaptation never estimates lower than the weakest-link fixed mode
  for (int s = 0; s < sc.nShips; ++s) CHECK(adEst[s].minMbps >= fixedEst[s].minMbps);
  // a mode that is not valid for the width is reported, not silently used
  mp20.L.mode = "VhtMcs9";  // VHT MCS9 is undefined at 20 MHz
  CHECK_THROWS_WITH(estimateL(sc, mp20, l20, PlanTraffic{}), "not valid");
}

#include <fstream>
#include <sstream>

TEST(planner_plan_csv_sweep_and_minimum_target) {
  const Scenario sc = loadScenario("tests/data/reference", 300.0, 1);
  ModelParams mp = acParams(40);
  const auto rows = computeLinkBudget(sc, mp);
  const double target = 0.05;
  const std::string path = ::testing::tmpdir() + "/plan_test.csv";
  writePlanCsv(path, rows, mp, target);
  std::ifstream f(path);
  std::string line;
  std::getline(f, line);
  CHECK(line == "step,band,i,j,snr_db,mode,rate_mbps,req_snr_db,outage_prob,usable,selected");
  int n = 0, selectedRows = 0;
  while (std::getline(f, line)) {
    ++n;
    std::vector<std::string> c;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) c.push_back(cell);
    CHECK(c.size() == 11);
    const double outage = std::stod(c[8]);
    CHECK((outage <= target) == (c[9] == "1"));
    if (c[10] == "1") { ++selectedRows; CHECK(c[9] == "1"); }
  }
  size_t expected = 0;
  for (const auto& r : rows) expected += modeTable("80211ac", r.band == Band::L ? 40 : 160).size();
  CHECK(n == static_cast<int>(expected));
  // one selected row per link that has any usable mode; the selection agrees with planBand
  const BandPlan l = planBand(rows, mp, Band::L, target);
  int usableLinks = 0;
  for (const auto& lp : l.links) usableLinks += lp.bestEntry >= 0;
  const BandPlan ku = planBand(rows, mp, Band::Ku, target);
  for (const auto& lp : ku.links) usableLinks += lp.bestEntry >= 0;
  CHECK(selectedRows == usableLinks);

  // minimum target: ship 0's link (7.7 dB at 40 MHz) needs ~11% per attempt even at the lowest mode
  LinkBudgetRow worst;
  const double need = minTargetAllLinksUsable(rows, mp, Band::L, &worst);
  CHECK(worst.i == 0 && worst.j == 5 && need > 0.05 && need < 0.2);
  CHECK(planBand(rows, mp, Band::L, need * 1.0001).anyUnusable == false);
  CHECK(planBand(rows, mp, Band::L, need * 0.999).anyUnusable == true);

  // sweep: raising the target never makes a ship that was ok become not ok
  NetworkOptions opt;
  PlanTraffic t;
  t.dataPktSize = 2200; t.dataOfferedMbps = 40.0; t.rtscts = true; t.adaptive = true;
  t.telemetryBytes = 2200; t.telemetryBurstPkts = 20; t.telemetryGapUs = 3000;
  mp.Ku.mode = "VhtMcs7"; mp.L.mode = "VhtMcs0";
  const auto sw = sweepTargets(sc, mp, rows, t, opt, {0.01, 0.05, 0.12, 0.3});
  CHECK(sw.size() == 4);
  for (size_t k = 1; k < sw.size(); ++k)
    for (size_t s = 0; s < sw[k].lOk.size(); ++s) {
      CHECK(!sw[k - 1].lOk[s] || sw[k].lOk[s]);
      CHECK(!sw[k - 1].kuOk[s] || sw[k].kuOk[s]);
    }
  bool allOkAtTop = true;
  for (size_t s = 0; s < sw.back().lOk.size(); ++s) allOkAtTop = allOkAtTop && sw.back().lOk[s] && sw.back().kuOk[s];
  CHECK(allOkAtTop);                       // at 30% every ship is fine
  CHECK(!sw.front().lOk[0]);               // at 1% ship 0 is not
}

TEST(planner_control_mode_follows_the_80211_control_response_rule) {
  // 802.11a: control frames use the data mode. HT/VHT/HE: highest legacy rate in {6,12,24} not above the data rate.
  CHECK(controlModeFor("80211a", "OfdmRate36Mbps", 20) == "OfdmRate36Mbps");
  CHECK(controlModeFor("80211ac", "VhtMcs0", 20) == "OfdmRate6Mbps");    // 6.5 Mbps: the case ns-3 fails with VhtMcs0 as control mode
  CHECK(controlModeFor("80211ac", "VhtMcs2", 20) == "OfdmRate12Mbps");  // 19.5 Mbps
  CHECK(controlModeFor("80211ac", "VhtMcs7", 160) == "OfdmRate24Mbps");
  CHECK(controlModeFor("80211n", "HtMcs7", 40) == "OfdmRate24Mbps");
  CHECK(controlModeFor("80211ax", "HeMcs0", 20) == "OfdmRate6Mbps");
  CHECK_THROWS_WITH(controlModeFor("80211ac", "VhtMcs9", 20), "not valid");
  CHECK(controlRateMbps("80211ac", 5.9) == 6.0 && controlRateMbps("80211ac", 11.9) == 6.0 && controlRateMbps("80211ac", 12.0) == 12.0);
}
