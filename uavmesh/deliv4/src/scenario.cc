#include "scenario.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <tuple>

#include "params.h"  // parseDouble / parseLong
#include "sha256.h"

namespace uavmesh {
namespace {

struct Row {
  int line;
  std::vector<std::string> f;
};

struct Csv {
  std::string label;
  std::vector<Row> rows;
  std::string sha256;
};

std::string trim(const std::string& s) {
  size_t a = 0, b = s.size();
  while (a < b && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r')) ++a;
  while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r')) --b;
  return s.substr(a, b - a);
}

Csv loadCsv(const std::string& path, const std::string& label, const std::string& header, size_t cols) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw InputError(label + ": cannot open '" + path + "' (file missing or unreadable)");
  std::ostringstream ss;
  ss << in.rdbuf();
  const std::string content = ss.str();
  Csv csv;
  csv.label = label;
  csv.sha256 = sha256Hex(content);
  if (content.empty()) throw InputError(label + ": file is empty (expected header '" + header + "')");

  std::istringstream lines(content);
  std::string line;
  int lineNo = 0;
  bool headerSeen = false;
  while (std::getline(lines, line)) {
    ++lineNo;
    if (lineNo == 1 && line.compare(0, 3, "\xEF\xBB\xBF") == 0) line.erase(0, 3);
    if (trim(line).empty()) continue;
    if (!headerSeen) {
      if (trim(line) != header)
        throw InputError(label + " line " + std::to_string(lineNo) + ": header mismatch. Expected '" +
                         header + "', found '" + trim(line) + "'");
      headerSeen = true;
      continue;
    }
    Row r;
    r.line = lineNo;
    std::stringstream ls(trim(line));
    std::string cell;
    while (std::getline(ls, cell, ',')) r.f.push_back(trim(cell));
    if (!trim(line).empty() && trim(line).back() == ',') r.f.emplace_back();
    if (r.f.size() != cols)
      throw InputError(label + " line " + std::to_string(lineNo) + ": expected " + std::to_string(cols) +
                       " columns, found " + std::to_string(r.f.size()) + " (truncated or malformed row)");
    csv.rows.push_back(std::move(r));
  }
  if (!headerSeen) throw InputError(label + ": no header line found");
  return csv;
}

double getNum(const Csv& c, const Row& r, size_t col, const char* name) {
  double v;
  if (!parseDouble(r.f[col], v))
    throw InputError(c.label + " line " + std::to_string(r.line) + ": column '" + name + "' value '" +
                     r.f[col] + "' is not a (finite) number");
  return v;
}

long getInt(const Csv& c, const Row& r, size_t col, const char* name) {
  long v;
  if (!parseLong(r.f[col], v))
    throw InputError(c.label + " line " + std::to_string(r.line) + ": column '" + name + "' value '" +
                     r.f[col] + "' is not an integer");
  return v;
}

std::string at(const Csv& c, const Row& r) { return c.label + " line " + std::to_string(r.line); }

void checkTime(const Csv& c, const Row& r, long step, double t, double stepS) {
  if (std::fabs(t - static_cast<double>(step) * stepS) > 1e-6 * std::max(1.0, std::fabs(t)))
    throw InputError(at(c, r) + ": t_s=" + r.f[1] + " but step " + std::to_string(step) + " x stepS (" +
                     std::to_string(stepS) + ") = " + std::to_string(static_cast<double>(step) * stepS) +
                     ". The scenario step length differs from --stepS; pass --stepS=<calc_interval*60>.");
}

}  // namespace

Scenario loadScenario(const std::string& dir, double stepS, int nUav) {
  if (!(stepS > 0)) throw InputError("stepS must be positive");
  if (nUav < 1) throw InputError("nUav must be at least 1");
  Scenario sc;
  sc.stepS = stepS;
  sc.nodesPath = dir + "/nodes.csv";
  sc.linksPath = dir + "/links.csv";

  const Csv nodes = loadCsv(sc.nodesPath, "nodes.csv", "step,t_s,node,x,y,z", 6);
  const Csv links = loadCsv(sc.linksPath, "links.csv", "step,t_s,i,j,band,dist_m", 6);
  sc.nodesSha256 = nodes.sha256;
  sc.linksSha256 = links.sha256;

  // ---- nodes.csv ----
  struct NodeRow { long step, node; double x, y, z; };
  std::vector<NodeRow> nr;
  std::set<std::pair<long, long>> seen;
  long maxStep = -1, maxNode = -1;
  for (const Row& r : nodes.rows) {
    const long step = getInt(nodes, r, 0, "step");
    const double t = getNum(nodes, r, 1, "t_s");
    const long node = getInt(nodes, r, 2, "node");
    NodeRow n{step, node, getNum(nodes, r, 3, "x"), getNum(nodes, r, 4, "y"), getNum(nodes, r, 5, "z")};
    if (step < 0 || node < 0) throw InputError(at(nodes, r) + ": step and node must be >= 0");
    checkTime(nodes, r, step, t, stepS);
    if (!seen.insert({step, node}).second)
      throw InputError(at(nodes, r) + ": duplicate row for step " + std::to_string(step) + " node " +
                       std::to_string(node));
    maxStep = std::max(maxStep, step);
    maxNode = std::max(maxNode, node);
    nr.push_back(n);
  }
  if (nr.empty()) throw InputError("nodes.csv: no data rows");
  sc.nSteps = static_cast<int>(maxStep + 1);
  sc.nNodes = static_cast<int>(maxNode + 1);
  std::vector<int> perStep(sc.nSteps, 0);
  for (const NodeRow& n : nr) ++perStep[n.step];
  for (int s = 0; s < sc.nSteps; ++s) {
    if (perStep[s] == 0)
      throw InputError("nodes.csv: steps are not contiguous - step " + std::to_string(s) +
                       " has no rows but step " + std::to_string(maxStep) + " exists");
    if (perStep[s] != sc.nNodes) {
      int missing = 0;
      for (int n = 0; n < sc.nNodes; ++n)
        if (!seen.count({s, n})) { missing = n; break; }
      throw InputError("nodes.csv: step " + std::to_string(s) + " is missing node " + std::to_string(missing) +
                       " (every step must list nodes 0.." + std::to_string(sc.nNodes - 1) + ")");
    }
  }
  sc.nUav = nUav;
  sc.nShips = sc.nNodes - nUav;
  if (sc.nShips < 1)
    throw InputError("nodes.csv has " + std::to_string(sc.nNodes) + " nodes but nUav=" + std::to_string(nUav) +
                     " leaves no ships");
  sc.pos.assign(sc.nSteps, std::vector<Vec3>(sc.nNodes));
  double maxShipZ = -1e300, minUavZ = 1e300;
  for (const NodeRow& n : nr) {
    sc.pos[n.step][n.node] = Vec3{n.x, n.y, n.z};
    if (n.node >= sc.nShips) minUavZ = std::min(minUavZ, n.z);
    else maxShipZ = std::max(maxShipZ, n.z);
  }
  if (!(minUavZ > maxShipZ))
    throw InputError("UAV must be the highest node index: with nUav=" + std::to_string(nUav) +
                     " nodes " + std::to_string(sc.nShips) + ".." + std::to_string(sc.nNodes - 1) +
                     " must all be above every ship (UAV min z=" + std::to_string(minUavZ) +
                     " m, ship max z=" + std::to_string(maxShipZ) + " m)");

  // ---- links.csv ----
  sc.edgeCount.assign(sc.nSteps, {0, 0});
  std::set<std::tuple<long, long, long, int>> seenEdge;
  int ignoredShipShipKu = 0, distMismatch = 0;
  std::string firstMismatch;
  for (const Row& r : links.rows) {
    const long step = getInt(links, r, 0, "step");
    const double t = getNum(links, r, 1, "t_s");
    const long i = getInt(links, r, 2, "i");
    const long j = getInt(links, r, 3, "j");
    const std::string band = r.f[4];
    const double dist = getNum(links, r, 5, "dist_m");
    if (step < 0 || step >= sc.nSteps)
      throw InputError(at(links, r) + ": step " + std::to_string(step) + " is outside 0.." +
                       std::to_string(sc.nSteps - 1) + " defined by nodes.csv");
    checkTime(links, r, step, t, stepS);
    if (i < 0 || j < 0 || i >= sc.nNodes || j >= sc.nNodes)
      throw InputError(at(links, r) + ": node index out of range (i=" + std::to_string(i) + ", j=" +
                       std::to_string(j) + ", nodes 0.." + std::to_string(sc.nNodes - 1) + ")");
    if (i == j) throw InputError(at(links, r) + ": self-link i == j == " + std::to_string(i));
    if (i > j)
      throw InputError(at(links, r) + ": edge listed with i > j (" + std::to_string(i) + "," +
                       std::to_string(j) + "); links.csv must hold each edge once with i < j "
                       "(reversed/asymmetric edge listing)");
    Band b;
    if (band == "L") b = Band::L;
    else if (band == "Ku") b = Band::Ku;
    else throw InputError(at(links, r) + ": band '" + band + "' must be 'L' or 'Ku'");
    if (!(dist > 0)) throw InputError(at(links, r) + ": dist_m must be > 0");
    if (b == Band::Ku && j < sc.nShips) {  // i < j < nShips: both ships
      ++ignoredShipShipKu;
      continue;
    }
    if (!seenEdge.insert({step, i, j, static_cast<int>(b)}).second)
      throw InputError(at(links, r) + ": duplicate " + band + " edge " + std::to_string(i) + "-" +
                       std::to_string(j) + " at step " + std::to_string(step));
    const Vec3& a = sc.pos[step][i];
    const Vec3& c = sc.pos[step][j];
    const double d3 = std::sqrt((a.x - c.x) * (a.x - c.x) + (a.y - c.y) * (a.y - c.y) + (a.z - c.z) * (a.z - c.z));
    if (std::fabs(d3 - dist) > 1.0) {
      if (distMismatch++ == 0)
        firstMismatch = at(links, r) + ": dist_m=" + r.f[5] + " but node positions give " + std::to_string(d3);
    }
    sc.edges.push_back(Edge{static_cast<int>(step), static_cast<int>(i), static_cast<int>(j), b, dist});
    ++sc.edgeCount[step][static_cast<int>(b)];
  }
  if (ignoredShipShipKu)
    sc.warnings.push_back("ignored " + std::to_string(ignoredShipShipKu) +
                          " ship-to-ship Ku row(s) in links.csv (no ship-ship Ku radio exists)");
  if (distMismatch)
    sc.warnings.push_back(std::to_string(distMismatch) +
                          " link(s) whose dist_m differs from node positions by > 1 m; first: " + firstMismatch);
  if (sc.edges.empty()) sc.warnings.push_back("links.csv contains no usable LoS edges");
  return sc;
}

void printScenarioSummary(std::ostream& os, const Scenario& sc) {
  os << "[scenario] nodes.csv : " << sc.nodesPath << "\n[scenario]   sha256 " << sc.nodesSha256
     << "\n[scenario] links.csv : " << sc.linksPath << "\n[scenario]   sha256 " << sc.linksSha256
     << "\n[scenario] " << sc.nNodes << " nodes (" << sc.nShips << " ships + " << sc.nUav << " UAV), "
     << sc.nSteps << " steps, step length " << sc.stepS << " s\n";
  for (int s = 0; s < sc.nSteps; ++s)
    os << "[scenario]   step " << s << ": L edges " << sc.edgeCount[s][0] << ", Ku edges "
       << sc.edgeCount[s][1] << "\n";
  for (const auto& w : sc.warnings) os << "[scenario] WARNING: " << w << "\n";
}

}  // namespace uavmesh
