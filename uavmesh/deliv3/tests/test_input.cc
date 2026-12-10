// T1 (input validation) plus SHA-256, link-budget and flag tests.
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <sstream>
#include <filesystem>
#include <fstream>
#include <tuple>
#include <unistd.h>

#include "linkbudget.h"
#include "params.h"
#include "scenario.h"
#include "sha256.h"
#include "testing.h"

using namespace uavmesh;
namespace fs = std::filesystem;

namespace {

struct TempDir {
  fs::path path;
  TempDir() {
    static int n = 0;
    path = fs::temp_directory_path() / ("uavmesh_t_" + std::to_string(getpid()) + "_" + std::to_string(n++));
    fs::create_directories(path);
  }
  ~TempDir() { std::error_code ec; fs::remove_all(path, ec); }
  std::string str() const { return path.string(); }
};

struct Fixture {
  std::vector<std::string> nodes, links;  // element 0 is the header
};

const double kPos[4][3] = {{0, 0, 25}, {10000, 0, 25}, {0, 10000, 25}, {5000, 5000, 3000}};

std::string fmt(const char* f, ...) __attribute__((format(printf, 1, 2)));
std::string fmt(const char* f, ...) {
  char buf[256];
  va_list ap;
  va_start(ap, f);
  std::vsnprintf(buf, sizeof buf, f, ap);
  va_end(ap);
  return buf;
}

std::string linkRow(int step, int i, int j, const char* band) {
  const double dx = kPos[i][0] - kPos[j][0], dy = kPos[i][1] - kPos[j][1], dz = kPos[i][2] - kPos[j][2];
  // positions shift east by 100 m per step but all nodes shift equally: distances are unchanged
  return fmt("%d,%d,%d,%d,%s,%.6f", step, step * 300, i, j, band, std::sqrt(dx * dx + dy * dy + dz * dz));
}

Fixture makeFixture() {
  Fixture f;
  f.nodes.push_back("step,t_s,node,x,y,z");
  for (int s = 0; s < 2; ++s)
    for (int n = 0; n < 4; ++n)
      f.nodes.push_back(fmt("%d,%d,%d,%.1f,%.1f,%.1f", s, s * 300, n, kPos[n][0] + 100.0 * s, kPos[n][1], kPos[n][2]));
  f.links.push_back("step,t_s,i,j,band,dist_m");
  for (auto [i, j] : {std::pair{0, 1}, {0, 2}, {1, 2}}) f.links.push_back(linkRow(0, i, j, "L"));
  f.links.push_back(linkRow(0, 0, 3, "L"));
  f.links.push_back(linkRow(0, 0, 3, "Ku"));
  f.links.push_back(linkRow(0, 1, 3, "Ku"));
  f.links.push_back(linkRow(1, 0, 1, "L"));
  f.links.push_back(linkRow(1, 1, 3, "L"));
  f.links.push_back(linkRow(1, 1, 3, "Ku"));
  return f;
}

void write(const TempDir& d, const char* name, const std::vector<std::string>& lines) {
  std::ofstream f(d.path / name, std::ios::binary);
  for (const auto& l : lines) f << l << "\n";
}

Scenario load(const Fixture& fx, TempDir& d) {
  write(d, "nodes.csv", fx.nodes);
  write(d, "links.csv", fx.links);
  return loadScenario(d.str(), 300.0, 1);
}

std::string loadError(const Fixture& fx) {
  TempDir d;
  return testing::thrownMessage([&] { load(fx, d); });
}

}  // namespace

TEST(sha256_known_vectors) {
  CHECK(sha256Hex("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(sha256Hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(sha256Hex(std::string(1000, 'a')) == "41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3");
}

TEST(T1_valid_scenario_loads) {
  TempDir d;
  const Scenario sc = load(makeFixture(), d);
  CHECK(sc.nNodes == 4 && sc.nShips == 3 && sc.nUav == 1 && sc.nSteps == 2);
  CHECK(sc.edgeCount[0][0] == 4 && sc.edgeCount[0][1] == 2);
  CHECK(sc.edgeCount[1][0] == 2 && sc.edgeCount[1][1] == 1);
  CHECK(sc.nodesSha256.size() == 64 && sc.linksSha256.size() == 64);
  CHECK(sc.warnings.empty());
}

TEST(T1_missing_files) {
  TempDir d;
  CHECK_THROWS_WITH(loadScenario(d.str(), 300, 1), "nodes.csv: cannot open");
  const Fixture fx = makeFixture();
  write(d, "nodes.csv", fx.nodes);
  CHECK_THROWS_WITH(loadScenario(d.str(), 300, 1), "links.csv: cannot open");
}

TEST(T1_header_mismatch) {
  Fixture fx = makeFixture();
  fx.nodes[0] = "step,t,node,x,y,z";
  CHECK(loadError(fx).find("nodes.csv line 1: header mismatch") != std::string::npos);
  fx = makeFixture();
  fx.links[0] = "step,t_s,i,j,band,dist";
  CHECK(loadError(fx).find("links.csv line 1: header mismatch") != std::string::npos);
}

TEST(T1_truncated_and_malformed) {
  Fixture fx = makeFixture();
  fx.nodes.back() = "1,300,3,5100";  // cut mid-row
  CHECK(loadError(fx).find("expected 6 columns, found 4") != std::string::npos);
  fx = makeFixture();
  fx.links[2] = "0,0,0,2,L,abc";
  CHECK(loadError(fx).find("is not a (finite) number") != std::string::npos);
  fx = makeFixture();
  fx.nodes.resize(1);  // header only
  CHECK(loadError(fx).find("no data rows") != std::string::npos);
}

TEST(T1_node_missing_at_a_step) {
  Fixture fx = makeFixture();
  fx.nodes.pop_back();  // drop UAV at last step (a truncated file)
  CHECK(loadError(fx).find("step 1 is missing node 3") != std::string::npos);
}

TEST(T1_noncontiguous_steps) {
  Fixture fx = makeFixture();
  for (size_t k = 5; k < fx.nodes.size(); ++k) fx.nodes[k] = "2,600" + fx.nodes[k].substr(fx.nodes[k].find(',', fx.nodes[k].find(',') + 1) - 0);
  CHECK(loadError(fx).find("steps are not contiguous") != std::string::npos);
}

TEST(T1_time_mismatch_with_stepS) {
  Fixture fx = makeFixture();
  TempDir d;
  write(d, "nodes.csv", fx.nodes);
  write(d, "links.csv", fx.links);
  CHECK_THROWS_WITH(loadScenario(d.str(), 60.0, 1), "pass --stepS=");
}

TEST(T1_link_row_problems) {
  Fixture fx = makeFixture();
  fx.links.push_back("0,0,3,1,Ku," + fmt("%.6f", 5000.0));  // reversed edge
  CHECK(loadError(fx).find("i > j") != std::string::npos);

  fx = makeFixture();
  fx.links.push_back(fx.links[1]);  // exact duplicate
  CHECK(loadError(fx).find("duplicate L edge 0-1") != std::string::npos);

  fx = makeFixture();
  fx.links[1] = "0,0,0,1,Ka,10000";
  CHECK(loadError(fx).find("must be 'L' or 'Ku'") != std::string::npos);

  fx = makeFixture();
  fx.links[1] = "5,1500,0,1,L,10000";
  CHECK(loadError(fx).find("outside 0..1") != std::string::npos);

  fx = makeFixture();
  fx.links[1] = "0,0,0,9,L,10000";
  CHECK(loadError(fx).find("out of range") != std::string::npos);

  fx = makeFixture();
  fx.links[1] = "0,0,2,2,L,10000";
  CHECK(loadError(fx).find("self-link") != std::string::npos);
}

TEST(T1_ship_ship_ku_is_warned_and_ignored) {
  Fixture fx = makeFixture();
  fx.links.push_back(linkRow(0, 0, 1, "Ku"));
  TempDir d;
  const Scenario sc = load(fx, d);
  CHECK(sc.edgeCount[0][1] == 2);  // not counted
  CHECK(sc.warnings.size() == 1 && sc.warnings[0].find("ship-to-ship Ku") != std::string::npos);
}

TEST(T1_uav_must_be_last_index) {
  Fixture fx = makeFixture();
  // swap the z of node 0 (ship) and node 3 (UAV) at every step
  for (auto& l : fx.nodes) {
    if (l.find(",0,0.0,0.0,25.0") != std::string::npos || l.find(",0,100.0,0.0,25.0") != std::string::npos)
      l = l.substr(0, l.rfind(',') + 1) + "3000.0";
    else if (l.find(",3,5000.0,5000.0,3000.0") != std::string::npos || l.find(",3,5100.0,5000.0,3000.0") != std::string::npos)
      l = l.substr(0, l.rfind(',') + 1) + "25.0";
  }
  CHECK(loadError(fx).find("UAV must be the highest node index") != std::string::npos);
}

TEST(T1_distance_mismatch_is_warning) {
  Fixture fx = makeFixture();
  fx.links[1] = "0,0,0,1,L,12000.000000";
  TempDir d;
  const Scenario sc = load(fx, d);
  CHECK(sc.warnings.size() == 1 && sc.warnings[0].find("differs from node positions") != std::string::npos);
}

TEST(flags_defaults_and_errors) {
  FlagSet f;
  CHECK(f.num("txKu") == 50 && f.integer("seaState") == 3 && f.flag("polV") && f.isUnset("reqSnrLDb"));
  CHECK_THROWS_WITH(f.parse({"--dataRateMbps=5"}), "has been removed");
  CHECK_THROWS_WITH(f.parse({"--lbandRateMbps=5"}), "has been removed");
  CHECK_THROWS_WITH(f.parse({"--nonsense=1"}), "unknown flag");
  CHECK_THROWS_WITH(f.parse({"--txL=abc"}), "not a number");
  FlagSet g;
  g.parse({"--stdKu=80211ac", "--widthKu=160", "--modeKu=VhtMcs7", "--useUav=0"});
  CHECK(!g.flag("useUav"));
  const ModelParams mp = modelParamsFromFlags(g);
  CHECK_NEAR(mp.Ku.reqSnrDb, 23.0, 1e-9);   // MCS table
  CHECK_NEAR(mp.L.reqSnrDb, 5.0, 1e-9);     // OfdmRate6Mbps -> MCS0
  FlagSet h;
  h.parse({"--reqSnrKuDb=12"});
  CHECK_NEAR(modelParamsFromFlags(h).Ku.reqSnrDb, 12.0, 1e-9);
  FlagSet bad;
  bad.parse({"--widthL=40"});  // 80211a is 20 MHz only
  CHECK_THROWS_WITH(modelParamsFromFlags(bad), "not valid for 80211a");
  FlagSet bad2;
  bad2.parse({"--seaState=11"});
  CHECK_THROWS_WITH(modelParamsFromFlags(bad2), "seaState must be 0..9");
}

TEST(mcs_mapping) {
  CHECK(mcsIndexFromMode("VhtMcs7") == 7 && mcsIndexFromMode("HeMcs11") == 11);
  CHECK(mcsIndexFromMode("HtMcs15") == 11);          // clamped to the 12-entry table, as the old code did
  CHECK(mcsIndexFromMode("OfdmRate54Mbps") == -1);   // legacy rates use --reqSnrDb
  CHECK(mcsIndexFromMode("Banana") == -1);
  // precedence as in the old MinSnrDbForMode: band flag > MCS table > reqSnrDb
  FlagSet f;
  f.parse({"--stdKu=80211ac", "--reqSnrDb=9", "--modeL=OfdmRate54Mbps"});
  const ModelParams mp = modelParamsFromFlags(f);
  CHECK(mp.Ku.mode == "VhtMcs7" && mp.Ku.reqSnrDb == 23.0);  // legacy default swapped to MCS 7; --reqSnrDb does not override the table
  CHECK(mp.L.reqSnrDb == 9.0);                                // legacy mode on L -> --reqSnrDb
}

TEST(linkbudget_rows_are_self_consistent) {
  TempDir d;
  const Scenario sc = load(makeFixture(), d);
  const ModelParams mp = modelParamsFromFlags(FlagSet());
  const auto rows = computeLinkBudget(sc, mp);
  CHECK(rows.size() == sc.edges.size());
  for (const auto& r : rows) {
    const BandParams& bp = r.band == Band::L ? mp.L : mp.Ku;
    CHECK_NEAR(r.rxDbm - r.snrDb, prop::noiseFloorDbm(bp.widthMHz, mp.noiseFigureDb), 1e-9);
    CHECK(r.outageProb >= 0.0 && r.outageProb <= 1.0);
    CHECK_NEAR(r.marginDb, r.snrDb - r.requiredSnrDb, 1e-9);
    if (r.band == Band::L) CHECK(r.pointLossDb == 0.0);
    else CHECK(r.pointLossDb > 0.0);
  }
  // First row is L 0-1 over 10 km between two ships (25 m): rx = tx + 2*gain - two-ray loss.
  CHECK_NEAR(rows[0].rxDbm, prop::wattsToDbm(30) + 6.0 - rows[0].twoRayDb, 1e-9);
  CHECK_NEAR(rows[0].distKm, 10.0, 1e-6);
  // Ship-UAV Ku link: both ends contribute pointing loss
  const double expect = prop::meanPointingLossDb(1.0, 30.0) + prop::meanPointingLossDb(1.5, 25.0);
  for (const auto& r : rows)
    if (r.band == Band::Ku) CHECK_NEAR(r.pointLossDb, expect, 1e-9);

  const std::string path = d.str() + "/out_linkbudget.csv";
  writeLinkBudgetCsv(path, rows);
  std::ifstream in(path);
  std::string header;
  std::getline(in, header);
  CHECK(header == "step,i,j,band,dist_km,h1_m,h2_m,fspl_db,two_ray_db,point_loss_db,rx_dbm,snr_db,outage_prob");
  int n = 0;
  std::string line;
  while (std::getline(in, line)) ++n;
  CHECK(n == static_cast<int>(rows.size()));
}

TEST(linkbudget_no_fading_outage_is_step_function) {
  TempDir d;
  const Scenario sc = load(makeFixture(), d);
  FlagSet f;
  f.parse({"--fading=0", "--reqSnrLDb=200"});
  const auto rows = computeLinkBudget(sc, modelParamsFromFlags(f));
  for (const auto& r : rows) {
    if (r.band == Band::L) CHECK(r.outageProb == 1.0);
    else CHECK(r.outageProb == 0.0);
  }
}

TEST(startup_report_flags_negative_margin) {
  TempDir d;
  const Scenario sc = load(makeFixture(), d);
  FlagSet f;
  f.parse({"--reqSnrLDb=200"});
  const ModelParams mp = modelParamsFromFlags(f);
  std::ostringstream os;
  const MarginReport rep = printStartupMarginReport(os, computeLinkBudget(sc, mp), mp);
  CHECK(rep.links == 6 && rep.negativeMargin == 4);
  CHECK(os.str().find("NEGATIVE MARGIN") != std::string::npos);
}

// ---- committed reference dataset (the real 5-ship scenario from losGenerationBands.py) ----
TEST(T1_reference_dataset_is_unchanged_and_loads) {
  const std::string dir = "tests/data/reference";
  const Scenario sc = loadScenario(dir, 300.0, 1);
  // Hashes recorded when the dataset was committed: a silent change to the input fails here.
  CHECK(sc.nodesSha256 == "8ae53652c46077ef35bc32672ce7c6913d3e45f4a2a81a478b7bda1fde45f57c");
  CHECK(sc.linksSha256 == "7804155fa73af8220345ddb675b7b5a36b1001e3f951f8b6e4090dc23e851765");
  CHECK(sc.nShips == 5 && sc.nUav == 1 && sc.nSteps == 12);
  for (int s = 0; s < sc.nSteps; ++s) CHECK(sc.edgeCount[s][0] == 8 && sc.edgeCount[s][1] == 5);
  CHECK(sc.warnings.empty());
  // every ship-UAV pair appears on L before Ku in links.csv (run_replications.py keeps the LAST row per pair)
  const ModelParams mp = modelParamsFromFlags(FlagSet());
  const auto rows = computeLinkBudget(sc, mp);
  CHECK(rows.size() == 156);
  for (size_t k = 1; k < rows.size(); ++k)
    if (rows[k].band == Band::L && rows[k].step == rows[k - 1].step && rows[k].i == rows[k - 1].i &&
        rows[k].j == rows[k - 1].j)
      CHECK(false);  // an L row directly after a Ku row of the same pair would flip which one the runner keeps
}
