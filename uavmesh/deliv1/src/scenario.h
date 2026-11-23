// Input loader for nodes.csv / links.csv written by losGenerationBands.export_for_ns3().
#pragma once
#include <array>
#include <iosfwd>
#include <stdexcept>
#include <string>
#include <vector>

namespace uavmesh {

struct InputError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

enum class Band { L = 0, Ku = 1 };
inline const char* bandName(Band b) { return b == Band::L ? "L" : "Ku"; }

struct Vec3 {
  double x = 0, y = 0, z = 0;
};

struct Edge {
  int step = 0, i = 0, j = 0;  // i < j
  Band band = Band::L;
  double distM = 0;
};

struct Scenario {
  int nNodes = 0, nShips = 0, nUav = 0, nSteps = 0;
  double stepS = 0;
  std::vector<std::vector<Vec3>> pos;       // [step][node] ENU metres
  std::vector<Edge> edges;                  // links.csv order, ignored rows removed
  std::vector<std::array<int, 2>> edgeCount;  // [step][band]
  std::string nodesPath, linksPath, nodesSha256, linksSha256;
  std::vector<std::string> warnings;
  bool isUav(int node) const { return node >= nShips; }
};

// Throws InputError (message names the file and line) on any validation failure.
// stepS: expected step length in seconds (t_s must equal step * stepS).
// nUav : the last nUav node indices are UAVs.
Scenario loadScenario(const std::string& dir, double stepS, int nUav);

void printScenarioSummary(std::ostream& os, const Scenario& sc);

}  // namespace uavmesh
