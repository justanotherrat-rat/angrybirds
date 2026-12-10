// Scenario-based rate planner: picks Wi-Fi modes from the link budget and estimates what each ship can
// sustain, BEFORE the simulation runs. Independent of ns-3. All throughput numbers here are ESTIMATES
// (single active sender, no frame aggregation); the simulation's measured values are the verdict.
#pragma once
#include <iosfwd>
#include <string>
#include <vector>

#include "linkbudget.h"
#include "params.h"
#include "scenario.h"

namespace uavmesh {

struct ModeEntry {
  std::string mode;   // ns-3 mode string (OfdmRate24Mbps, HtMcs3, VhtMcs7, HeMcs9)
  double rateMbps;    // PHY data rate, 1 spatial stream, 0.8 us GI (HE: 3.2 us)
  double reqSnrDb;    // minimum SNR (MCS table; legacy rates map to their equivalent MCS)
};

// Valid modes for a standard and channel width, ascending by rate. Throws std::invalid_argument.
std::vector<ModeEntry> modeTable(const std::string& standard, int widthMHz);
double phyRateMbps(const std::string& standard, int mcs, int widthMHz);

// Rate (Mbps) of the control frames (RTS/CTS/ACK) for a data rate: 802.11a uses the data rate itself; HT/VHT/HE
// use the highest legacy OFDM rate of {6, 12, 24} not above it (802.11 control-response rule).
double controlRateMbps(const std::string& standard, double dataRateMbps);
std::string controlModeFor(const std::string& standard, const std::string& dataMode, int widthMHz);

// Airtime (us) of one unicast UDP frame exchange without aggregation: DIFS + mean backoff
// [+ RTS/CTS] + PHY header + MAC/LLC/IP/UDP overhead + payload + SIFS + ACK, control frames at the data rate.
double frameAirtimeUs(const std::string& standard, double rateMbps, int payloadBytes, bool rtscts);

struct LinkPlan {
  int step = 0, i = 0, j = 0;
  double snrDb = 0;
  int bestEntry = -1;     // highest table entry with outage <= target; -1 = unusable even at the lowest
  double rateMbps = 0;    // PHY rate of bestEntry (0 if unusable)
};

struct BandPlan {
  Band band = Band::L;
  std::vector<ModeEntry> table;
  std::vector<LinkPlan> links;
  int fixedEntry = 0;       // weakest link's best entry (0 if some link is unusable)
  bool anyUnusable = false;
  LinkPlan limiting;        // the link that limits fixedEntry
  bool empty() const { return links.empty(); }
};

BandPlan planBand(const std::vector<LinkBudgetRow>& rows, const ModelParams& mp, Band band, double outageTarget);

// Sets bp.mode / reqSnrDb / reqSnrSource from the plan's fixed entry (only when bp.autoMode).
void applyAutoMode(BandParams& bp, const BandPlan& plan);

struct PlanTraffic {
  int telemetryBytes = 128, telemetryBurstPkts = 1;
  double telemetryGapUs = 10000;
  int dataPktSize = 1024;
  double dataOfferedMbps = 0;   // per-ship pacing of Ku bursts
  bool rtscts = false;
  bool adaptive = false;        // rateAdapt=ideal: each link uses its own best rate
};

struct ShipEstimate {
  int ship = 0;
  double minMbps = 0;     // worst step
  int worstStep = 0;
  double offeredMbps = 0;
  int unusableDests = 0;  // destinations whose path has a link below the mode requirement (their packets are lost), at the worst step
};
std::vector<ShipEstimate> estimateKu(const Scenario& sc, const ModelParams& mp, const BandPlan& kuPlan, const PlanTraffic& t);
std::vector<ShipEstimate> estimateL(const Scenario& sc, const ModelParams& mp, const BandPlan& lPlan, const PlanTraffic& t);

// <out>_plan.csv (long format, one row per link x step x mode): step,band,i,j,snr_db,mode,rate_mbps,req_snr_db,outage_prob,
// usable,selected. `outage_prob` is the per-attempt fading outage of that link at that mode; `usable` = outage <= target;
// `selected` marks the mode the planner picks for the link. The outage on the band's LOWEST mode is the smallest
// --rateOutageTarget at which that link is usable at all.
void writePlanCsv(const std::string& path, const std::vector<LinkBudgetRow>& rows, const ModelParams& mp, double target);

// Smallest --rateOutageTarget at which EVERY link of the band is usable at its lowest mode (and the link that sets it).
double minTargetAllLinksUsable(const std::vector<LinkBudgetRow>& rows, const ModelParams& mp, Band band,
                               LinkBudgetRow* worst = nullptr);

struct SweepRow {
  double target = 0;
  std::vector<bool> kuOk, lOk;  // per ship: estimate and offered load both above the objective
};
// Re-plans at each target. `mpPre` must be the parameters BEFORE applyAutoMode (so auto bands re-pick their mode).
std::vector<SweepRow> sweepTargets(const Scenario& sc, const ModelParams& mpPre, const std::vector<LinkBudgetRow>& rows,
                                   const PlanTraffic& t, const NetworkOptions& opt, const std::vector<double>& grid);
void printTargetSweep(std::ostream& os, const std::vector<SweepRow>& sweep, const NetworkOptions& opt);

// Console report: chosen modes, limiting links, per-ship estimates vs the objectives.
void printPlanReport(std::ostream& os, const Scenario& sc, const ModelParams& mp, const BandPlan& l,
                     const BandPlan& ku, const std::vector<ShipEstimate>& kuEst,
                     const std::vector<ShipEstimate>& lEst, const PlanTraffic& t, const NetworkOptions& opt);

}  // namespace uavmesh
