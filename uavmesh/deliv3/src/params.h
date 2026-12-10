// Command-line flag registry (every flag name/default from the scope, Section 10)
// and the typed radio/channel parameter set derived from it.
#pragma once
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "propagation.h"

namespace uavmesh {

struct FlagError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

bool parseDouble(const std::string& s, double& out);  // strict, finite only
bool parseLong(const std::string& s, long& out);      // strict

// Flags are given as --name=value (bare --name means 1 for boolean flags).
class FlagSet {
 public:
  FlagSet();
  void parse(const std::vector<std::string>& args);
  bool isUserSet(const std::string& name) const;
  bool isUnset(const std::string& name) const;  // optional flag left empty
  std::string str(const std::string& name) const;
  double num(const std::string& name) const;
  long integer(const std::string& name) const;
  bool flag(const std::string& name) const;
  // name -> resolved value, sorted by name (for _meta.json).
  std::vector<std::pair<std::string, std::string>> resolved() const;

 private:
  struct Def {
    char type;  // s string, d double, D optional double, i integer, b bool
    std::string value;
    bool user = false;
  };
  std::map<std::string, Def> defs_;
  void add(const std::string& name, char type, const std::string& def);
  const Def& get(const std::string& name) const;
};

struct BandParams {
  std::string name;  // "L" or "Ku"
  double freqGHz = 0, widthMHz = 0;
  std::string standard, mode;
  double reqSnrDb = 0;
  std::string reqSnrSource;  // how reqSnrDb was chosen (printed at start-up)
  bool autoMode = false;  // mode "auto": chosen by the rate planner from the scenario
  double txShipDbm = 0, txUavDbm = 0;
  double gainShipDbi = 0, gainUavDbi = 0;
};

struct PointingParams {
  double coeffDb = 12.0;   // loss = coeff * (err/beamwidth)^2
  double capDb = 30.0;
  double beamK = 27000.0;  // beamwidth_deg = sqrt(beamK / linear gain)
  double sigmaShipDeg = 1.0, sigmaUavDeg = 1.5, tauS = 20.0;
};

struct ModelParams {
  BandParams L, Ku;
  double noiseFigureDb = 7, noiseDensityDbmHz = -174;
  bool fading = true;
  double kShipShipDb = 6, kUavDb = 10;
  prop::SeaParams sea;
  int seaState = 3;  // Douglas sea state (for the summary line)
  PointingParams pointing;
  double rxMinDbm = -100;
  // Lowest RSSI the PHY may detect/decode (RxSensitivity, CcaSensitivity, preamble-detection MinimumRssi).
  double phyMinRssiDbm = -101;
  double stepS = 300;
  int nUav = 1;
  bool useUav = true;  // false: edges touching the UAV are skipped (ships-only baseline)
};

constexpr int kAppHeaderBytes = 24;  // header carried inside every application packet (counts toward its size)

struct TrafficOptions {
  double warmup = 30.0, drainS = 2.0;
  double telemetryPeriodS = 5.0;
  int telemetryBytes = 128, telemetryBurstPkts = 1;
  double telemetryPktGapUs = 10000.0;
  std::string telemetryOrder = "dest";
  bool telemetryQos = true;
  double dataPeriodMin = 6.0;
  long dataBytes = 500000;
  int dataPktSize = 1024;
  double dataPktGapMs = 5.0;
  double dataBurstRateMbps = 0.0;  // 0 = unset: pace by dataPktGapMs
  bool lossAttribution = true;
};
TrafficOptions trafficOptionsFromFlags(const FlagSet& flags);

// Network-level options (Wi-Fi extras, routing, link-dynamics timing). Independent of ns-3.
struct NetworkOptions {
  std::string routing = "olsr";   // olsr | aodv
  bool pinDataKu = true;          // data to Ku addresses goes straight out of the Ku interface
  double rateOutageTarget = 0.05; // planner: max per-attempt fading outage on any link (5% => ETX ~1.05/hop, <1e-9 residual after 7 tries)
  double kuTargetMbps = 33.33, lTargetMbps = 5.0;  // planner verdicts only
  std::string telemetryOrder = "interleave";  // interleave (default) | dest (one destination at a time)
  bool rtscts = false;
  bool telemetryQos = true;       // telemetry gets a high-priority Wi-Fi access category (QoS enabled on the L MACs)
  std::string rateAdapt = "none"; // none | ideal
  double refreshS = 5.0, rampS = 20.0;
  double simTime = 0.0;           // 0 -> n_steps * stepS
  bool printRoutes = false;
  bool assertRoutes = true;       // fail the run (exit 3) if the routing audit finds violations
  int run = 1;
};
NetworkOptions networkOptionsFromFlags(const FlagSet& flags);

// Throws FlagError on invalid combinations (bad standard/width, seaState outside 0..9, ...).
ModelParams modelParamsFromFlags(const FlagSet& flags);

// MCS index (clamped to 11) of a mode string containing "Mcs"; -1 for legacy OfdmRate modes.
int mcsIndexFromMode(const std::string& mode);
// Minimum SNR (dB) per MCS 0..11: 5, 8, 10, 13, 17, 21, 22, 23, 28, 30, 33, 35.
double minSnrForMcs(int mcs);

}  // namespace uavmesh
