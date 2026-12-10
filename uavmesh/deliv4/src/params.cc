#include "params.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>

namespace uavmesh {

bool parseDouble(const std::string& s, double& out) {
  if (s.empty()) return false;
  char* end = nullptr;
  const double v = std::strtod(s.c_str(), &end);
  if (end == s.c_str() || *end != '\0' || !std::isfinite(v)) return false;
  out = v;
  return true;
}

bool parseLong(const std::string& s, long& out) {
  if (s.empty()) return false;
  char* end = nullptr;
  const long v = std::strtol(s.c_str(), &end, 10);
  if (end == s.c_str() || *end != '\0') return false;
  out = v;
  return true;
}

void FlagSet::add(const std::string& name, char type, const std::string& def) {
  defs_[name] = Def{type, def, false};
}

FlagSet::FlagSet() {
  // ---- existing flags (names and defaults must not change; Section 10) ----
  add("dir", 's', "sim-out/exports/direct");
  add("out", 's', "result");
  add("routing", 's', "olsr");
  add("useUav", 'b', "1");
  add("telemetryPeriodS", 'd', "5");
  add("telemetryBytes", 'i', "128");
  add("dataPeriodMin", 'd', "6");
  add("dataBytes", 'i', "500000");
  add("dataPktSize", 'i', "1024");
  add("dataPktGapMs", 'd', "5");
  add("modeL", 's', "OfdmRate6Mbps");
  add("modeKu", 's', "OfdmRate6Mbps");
  add("stdL", 's', "80211a");
  add("stdKu", 's', "80211a");
  add("widthL", 'i', "20");
  add("widthKu", 'i', "20");
  add("reqSnrDb", 'd', "5");
  add("reqSnrLDb", 'D', "");
  add("reqSnrKuDb", 'D', "");
  add("freqL", 'd', "1.5");
  add("freqKu", 'd', "16");
  add("txL", 'd', "30");
  add("txLUav", 'd', "30");
  add("txKu", 'd', "50");
  add("gainL", 'd', "3");
  add("gainLUav", 'd', "3");
  add("gainKuShip", 'd', "30");
  add("gainKuUav", 'd', "25");
  add("nf", 'd', "7");
  add("fading", 'b', "1");
  add("fadeKssDb", 'd', "6");
  add("fadeKsuDb", 'd', "10");
  add("pointSigmaShipDeg", 'd', "1");
  add("pointSigmaUavDeg", 'd', "1.5");
  add("pointTauS", 'd', "20");
  add("seaState", 'i', "3");
  add("seaTempC", 'd', "20");
  add("salinity", 'd', "35");
  add("polV", 'b', "1");
  add("warmup", 'd', "30");
  add("stepS", 'd', "300");
  add("simTime", 'd', "0");
  add("printRoutes", 'b', "0");
  add("rtscts", 'b', "0");
  add("refreshS", 'd', "5");
  add("rampS", 'd', "20");
  add("run", 'i', "1");
  // ---- new flags from the scope ----
  add("pinDataKu", 'b', "1");
  add("telemetryQos", 'b', "1");
  add("rateAdapt", 's', "none");
  add("telemetryBurstPkts", 'i', "1");
  add("telemetryPktGapUs", 'd', "10000");
  add("dataBurstRateMbps", 'D', "");
  add("burstSync", 'b', "0");
  add("burstJitterMs", 'd', "10");
  add("lossAttribution", 'b', "1");
  // ---- new flags introduced by deliverable 1 (assumptions made explicit) ----
  add("nUav", 'i', "1");                // UAVs are the last nUav node indices
  add("rxMinDbm", 'd', "-100");         // received-signal objective
  add("noiseDensityDbmHz", 'd', "-174");
  add("pointCoeffDb", 'd', "12");
  add("pointCapDb", 'd', "30");
  add("beamK", 'd', "27000");
  add("asymFactor", 'd', "20");         // two-ray asymptotic-phase switch: d > asymFactor*(h1+h2)
  add("minSum", 'd', "0.001");          // two-ray |sum| clamp
  add("phyMinRssiDbm", 'd', "-101");     // ns-3 defaults (-82 dBm CCA / preamble detect) reject links the -100 dBm objective needs
  add("assertRoutes", 'b', "1");
  add("arpQueue", 'i', "3");              // ns-3 ArpCache PendingQueueSize: packets held per neighbour while ARP resolves
  add("rateOutageTarget", 'd', "0.05");  // planner: highest MCS whose fading outage <= this on every link
  add("kuTargetMbps", 'd', "33.33");     // planner verdict targets (objectives)
  add("lTargetMbps", 'd', "5");
  add("telemetryOrder", 's', "interleave");  // interleave (default, measured better) | dest
  add("drainS", 'd', "2");                // a burst/round is only started if it ends this long before simTime        // exit 3 when the routing audit finds a violation
}

const FlagSet::Def& FlagSet::get(const std::string& name) const {
  auto it = defs_.find(name);
  if (it == defs_.end()) throw FlagError("internal: flag '" + name + "' is not registered");
  return it->second;
}

void FlagSet::parse(const std::vector<std::string>& args) {
  for (const std::string& a : args) {
    if (a.rfind("--", 0) != 0)
      throw FlagError("unexpected argument '" + a + "' (flags look like --name=value)");
    const auto eq = a.find('=');
    const std::string name = a.substr(2, eq == std::string::npos ? std::string::npos : eq - 2);
    std::string val = eq == std::string::npos ? "" : a.substr(eq + 1);
    if (name == "dataRateMbps" || name == "lbandRateMbps")
      throw FlagError("--" + name + " has been removed together with the saturating constant-rate "
                      "flows. Use dataBurstRateMbps / telemetryBurstPkts / telemetryPktGapUs, and "
                      "stop passing it from the runner scripts.");
    auto it = defs_.find(name);
    if (it == defs_.end()) throw FlagError("unknown flag --" + name);
    Def& d = it->second;
    if (eq == std::string::npos) {
      if (d.type != 'b') throw FlagError("flag --" + name + " needs a value (--" + name + "=...)");
      val = "1";
    }
    switch (d.type) {
      case 'd': { double v; if (!parseDouble(val, v)) throw FlagError("--" + name + ": '" + val + "' is not a number"); break; }
      case 'D': { double v; if (!val.empty() && !parseDouble(val, v)) throw FlagError("--" + name + ": '" + val + "' is not a number"); break; }
      case 'i': { long v; if (!parseLong(val, v)) throw FlagError("--" + name + ": '" + val + "' is not an integer"); break; }
      case 'b': {
        std::string l = val;
        std::transform(l.begin(), l.end(), l.begin(), [](unsigned char c) { return std::tolower(c); });
        if (l == "1" || l == "true") val = "1";
        else if (l == "0" || l == "false") val = "0";
        else throw FlagError("--" + name + ": '" + val + "' is not a boolean (0/1/true/false)");
        break;
      }
      default: break;
    }
    d.value = val;
    d.user = true;
  }
}

bool FlagSet::isUserSet(const std::string& n) const { return get(n).user; }
bool FlagSet::isUnset(const std::string& n) const { return get(n).value.empty(); }
std::string FlagSet::str(const std::string& n) const { return get(n).value; }
double FlagSet::num(const std::string& n) const {
  double v = 0;
  if (!parseDouble(get(n).value, v)) throw FlagError("flag --" + n + " has no numeric value");
  return v;
}
long FlagSet::integer(const std::string& n) const {
  long v = 0;
  if (!parseLong(get(n).value, v)) throw FlagError("flag --" + n + " has no integer value");
  return v;
}
bool FlagSet::flag(const std::string& n) const { return get(n).value == "1"; }

std::vector<std::pair<std::string, std::string>> FlagSet::resolved() const {
  std::vector<std::pair<std::string, std::string>> out;
  for (const auto& kv : defs_) out.emplace_back(kv.first, kv.second.value);
  return out;
}

// ---------------------------------------------------------------------------

double minSnrForMcs(int mcs) {
  static const double t[12] = {5, 8, 10, 13, 17, 21, 22, 23, 28, 30, 33, 35};
  if (mcs < 0 || mcs > 11) throw FlagError("MCS index must be 0..11");
  return t[mcs];
}

int mcsIndexFromMode(const std::string& mode) {
  // Old MinSnrDbForMode: any mode containing "Mcs" indexes the table (clamped to 11); legacy
  // OfdmRate modes have no table entry and use --reqSnrDb.
  const auto at = mode.find("Mcs");
  if (at == std::string::npos) return -1;
  long v;
  if (!parseLong(mode.substr(at + 3), v) || v < 0) return -1;
  return static_cast<int>(std::min<long>(v, 11));
}

namespace {

void checkStdWidth(const std::string& band, const std::string& std_, long width) {
  if (std_ != "80211a" && std_ != "80211n" && std_ != "80211ac" && std_ != "80211ax")
    throw FlagError("std" + band + "='" + std_ + "' must be one of 80211a, 80211n, 80211ac, 80211ax");
  const bool ok = (std_ == "80211a")   ? width == 20
                  : (std_ == "80211n") ? (width == 20 || width == 40)
                                       : (width == 20 || width == 40 || width == 80 || width == 160);
  if (!ok) throw FlagError("width" + band + "=" + std::to_string(width) + " MHz is not valid for " + std_);
}

BandParams bandFrom(const FlagSet& f, const std::string& band) {
  const bool l = band == "L";
  BandParams b;
  b.name = band;
  b.freqGHz = f.num(l ? "freqL" : "freqKu");
  b.widthMHz = static_cast<double>(f.integer(l ? "widthL" : "widthKu"));
  b.standard = f.str(l ? "stdL" : "stdKu");
  b.mode = f.str(l ? "modeL" : "modeKu");
  b.autoMode = (b.mode == "auto");
  // Old behaviour: a non-802.11a standard with the legacy OFDM default mode gets MCS 7.
  if (!b.autoMode && b.standard != "80211a" && b.mode.rfind("OfdmRate", 0) == 0) {
    b.mode = b.standard == "80211n" ? "HtMcs7" : b.standard == "80211ac" ? "VhtMcs7" : "HeMcs7";
  }
  if (b.freqGHz <= 0) throw FlagError("freq" + band + " must be > 0");
  checkStdWidth(band, b.standard, static_cast<long>(b.widthMHz));
  const double txShipW = f.num(l ? "txL" : "txKu"), txUavW = f.num(l ? "txLUav" : "txKu");
  if (txShipW <= 0 || txUavW <= 0) throw FlagError("transmit powers (W) must be > 0");
  b.txShipDbm = prop::wattsToDbm(txShipW);
  b.txUavDbm = prop::wattsToDbm(txUavW);
  b.gainShipDbi = f.num(l ? "gainL" : "gainKuShip");
  b.gainUavDbi = f.num(l ? "gainLUav" : "gainKuUav");

  // Required SNR precedence (identical to the old MinSnrDbForMode logic):
  // per-band flag > MCS table (mode contains "Mcs") > --reqSnrDb.
  const std::string bandFlag = l ? "reqSnrLDb" : "reqSnrKuDb";
  const int mcs = mcsIndexFromMode(b.mode);
  if (b.autoMode) {  // provisional until the rate planner has chosen a mode
    b.reqSnrDb = f.num("reqSnrDb");
    b.reqSnrSource = "pending rate planner (mode auto)";
  } else if (!f.isUnset(bandFlag)) {
    b.reqSnrDb = f.num(bandFlag);
    b.reqSnrSource = "--" + bandFlag;
  } else if (mcs >= 0) {
    b.reqSnrDb = minSnrForMcs(mcs);
    b.reqSnrSource = "MCS table (" + b.mode + " -> MCS " + std::to_string(mcs) + ")";
  } else {
    b.reqSnrDb = f.num("reqSnrDb");
    b.reqSnrSource = "--reqSnrDb (legacy mode '" + b.mode + "' has no MCS table entry)";
  }
  return b;
}

}  // namespace

ModelParams modelParamsFromFlags(const FlagSet& f) {
  ModelParams p;
  p.L = bandFrom(f, "L");
  p.Ku = bandFrom(f, "Ku");
  p.noiseFigureDb = f.num("nf");
  p.noiseDensityDbmHz = f.num("noiseDensityDbmHz");
  p.fading = f.flag("fading");
  p.kShipShipDb = f.num("fadeKssDb");
  p.kUavDb = f.num("fadeKsuDb");
  p.pointing.coeffDb = f.num("pointCoeffDb");
  p.pointing.capDb = f.num("pointCapDb");
  p.pointing.beamK = f.num("beamK");
  p.pointing.sigmaShipDeg = f.num("pointSigmaShipDeg");
  p.pointing.sigmaUavDeg = f.num("pointSigmaUavDeg");
  p.pointing.tauS = f.num("pointTauS");
  const long ss = f.integer("seaState");
  if (ss < 0 || ss > 9) throw FlagError("seaState must be 0..9");
  p.seaState = static_cast<int>(ss);
  p.sea.rmsWaveHeightM = prop::douglasRmsWaveHeightM(static_cast<int>(ss));
  p.sea.tempC = f.num("seaTempC");
  p.sea.salinityPpt = f.num("salinity");
  p.sea.verticalPol = f.flag("polV");
  p.sea.asymptoticFactor = f.num("asymFactor");
  p.sea.minSum = f.num("minSum");
  p.rxMinDbm = f.num("rxMinDbm");
  p.phyMinRssiDbm = f.num("phyMinRssiDbm");
  p.useUav = f.flag("useUav");
  p.stepS = f.num("stepS");
  if (p.stepS <= 0) throw FlagError("stepS must be > 0");
  p.nUav = static_cast<int>(f.integer("nUav"));
  if (p.nUav < 1) throw FlagError("nUav must be >= 1");
  return p;
}

}  // namespace uavmesh

namespace uavmesh {

NetworkOptions networkOptionsFromFlags(const FlagSet& f) {
  NetworkOptions o;
  o.routing = f.str("routing");
  if (o.routing != "olsr" && o.routing != "aodv") throw FlagError("routing must be olsr or aodv");
  o.pinDataKu = f.flag("pinDataKu");
  o.rtscts = f.flag("rtscts");
  o.telemetryQos = f.flag("telemetryQos");
  if (f.flag("burstSync"))
    throw FlagError("burstSync=1 is not supported: Ku bursts and telemetry rounds are staggered (ship s starts "
                    "s/N of a period late). burstJitterMs is accepted but unused.");
  o.rateOutageTarget = f.num("rateOutageTarget");
  if (!(o.rateOutageTarget > 0 && o.rateOutageTarget < 1)) throw FlagError("rateOutageTarget must be in (0,1)");
  o.kuTargetMbps = f.num("kuTargetMbps");
  o.lTargetMbps = f.num("lTargetMbps");
  o.telemetryOrder = f.str("telemetryOrder");
  if (o.telemetryOrder != "dest" && o.telemetryOrder != "interleave")
    throw FlagError("telemetryOrder must be dest or interleave");
  o.rateAdapt = f.str("rateAdapt");
  if (o.rateAdapt != "none" && o.rateAdapt != "ideal") throw FlagError("rateAdapt must be none or ideal");
  o.refreshS = f.num("refreshS");
  o.rampS = f.num("rampS");
  if (o.refreshS <= 0) throw FlagError("refreshS must be > 0");
  if (o.rampS < 0) throw FlagError("rampS must be >= 0");
  o.simTime = f.num("simTime");
  if (o.simTime < 0) throw FlagError("simTime must be >= 0");
  o.printRoutes = f.flag("printRoutes");
  o.assertRoutes = f.flag("assertRoutes");
  o.run = static_cast<int>(f.integer("run"));
  return o;
}

}  // namespace uavmesh

namespace uavmesh {

TrafficOptions trafficOptionsFromFlags(const FlagSet& f) {
  TrafficOptions t;
  t.warmup = f.num("warmup");
  t.drainS = f.num("drainS");
  t.telemetryPeriodS = f.num("telemetryPeriodS");
  t.telemetryBytes = static_cast<int>(f.integer("telemetryBytes"));
  t.telemetryBurstPkts = static_cast<int>(f.integer("telemetryBurstPkts"));
  t.telemetryPktGapUs = f.num("telemetryPktGapUs");
  t.telemetryOrder = f.str("telemetryOrder");
  t.telemetryQos = f.flag("telemetryQos");
  t.dataPeriodMin = f.num("dataPeriodMin");
  t.dataBytes = f.integer("dataBytes");
  t.dataPktSize = static_cast<int>(f.integer("dataPktSize"));
  t.dataPktGapMs = f.num("dataPktGapMs");
  t.dataBurstRateMbps = f.isUnset("dataBurstRateMbps") ? 0.0 : f.num("dataBurstRateMbps");
  t.lossAttribution = f.flag("lossAttribution");
  auto sizeOk = [](const char* name, int v) {
    // 2304 B is the Wi-Fi MSDU limit; IP + UDP headers take 28 B, so larger payloads would fragment.
    if (v < kAppHeaderBytes || v > 2276)
      throw FlagError(std::string(name) + "=" + std::to_string(v) + " must be between " + std::to_string(kAppHeaderBytes) +
                      " (application header) and 2276 (no IP fragmentation)");
  };
  sizeOk("telemetryBytes", t.telemetryBytes);
  sizeOk("dataPktSize", t.dataPktSize);
  if (t.telemetryBurstPkts < 1) throw FlagError("telemetryBurstPkts must be >= 1");
  if (t.dataBytes < 1) throw FlagError("dataBytes must be >= 1");
  if (t.telemetryPeriodS <= 0 || t.dataPeriodMin <= 0 || t.telemetryPktGapUs <= 0 || t.dataPktGapMs <= 0)
    throw FlagError("periods and packet gaps must be > 0");
  if (t.dataBurstRateMbps < 0) throw FlagError("dataBurstRateMbps must be > 0 when set");
  if (t.warmup < 0 || t.drainS < 0) throw FlagError("warmup and drainS must be >= 0");
  return t;
}

}  // namespace uavmesh
