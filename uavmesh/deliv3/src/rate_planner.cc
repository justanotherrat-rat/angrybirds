#include "rate_planner.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <queue>
#include <stdexcept>

#include "propagation.h"

namespace uavmesh {
namespace {

const double kBitsPerSubcarrier[12] = {0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 4.5, 5.0, 6.0, 20.0 / 3.0, 7.5, 25.0 / 3.0};
const int kLegacyRates[8] = {6, 9, 12, 18, 24, 36, 48, 54};
const int kLegacySnrMcs[8] = {0, 1, 1, 2, 3, 4, 5, 6};  // equivalent MCS used for the SNR requirement

int dataSubcarriers(const std::string& std_, int width) {
  const bool ax = std_ == "80211ax";
  switch (width) {
    case 20: return ax ? 234 : 52;
    case 40: return ax ? 468 : 108;
    case 80: return ax ? 980 : 234;
    case 160: return ax ? 1960 : 468;
  }
  throw std::invalid_argument("unsupported channel width " + std::to_string(width));
}

std::string modeName(const std::string& std_, int mcs) {
  return std::string(std_ == "80211n" ? "HtMcs" : std_ == "80211ac" ? "VhtMcs" : "HeMcs") + std::to_string(mcs);
}

double preambleUs(const std::string& std_) {
  if (std_ == "80211a") return 20.0;
  if (std_ == "80211n") return 36.0;
  if (std_ == "80211ac") return 40.0;
  return 44.0;
}

}  // namespace

double phyRateMbps(const std::string& std_, int mcs, int width) {
  if (std_ == "80211a") throw std::invalid_argument("legacy rates come from the mode string");
  const int maxMcs = std_ == "80211n" ? 7 : std_ == "80211ac" ? 9 : 11;
  if (mcs < 0 || mcs > maxMcs) throw std::invalid_argument("MCS out of range for " + std_);
  if (std_ == "80211n" && width != 20 && width != 40) throw std::invalid_argument("802.11n supports 20/40 MHz");
  if (std_ == "80211ac" && mcs == 9 && width == 20) throw std::invalid_argument("VHT MCS9 is not defined at 20 MHz (1 stream)");
  const double symbolUs = std_ == "80211ax" ? 13.6 : 4.0;
  return dataSubcarriers(std_, width) * kBitsPerSubcarrier[mcs] / symbolUs;
}

std::vector<ModeEntry> modeTable(const std::string& std_, int width) {
  std::vector<ModeEntry> t;
  if (std_ == "80211a") {
    if (width != 20) throw std::invalid_argument("802.11a is 20 MHz only");
    for (int k = 0; k < 8; ++k)
      t.push_back({"OfdmRate" + std::to_string(kLegacyRates[k]) + "Mbps", double(kLegacyRates[k]), minSnrForMcs(kLegacySnrMcs[k])});
    return t;
  }
  const int maxMcs = std_ == "80211n" ? 7 : std_ == "80211ac" ? 9 : 11;
  for (int m = 0; m <= maxMcs; ++m) {
    if (std_ == "80211ac" && m == 9 && width == 20) continue;
    t.push_back({modeName(std_, m), phyRateMbps(std_, m, width), minSnrForMcs(m)});
  }
  return t;
}

double controlRateMbps(const std::string& std_, double rate) {
  if (std_ == "80211a") return rate;
  return rate >= 24.0 ? 24.0 : rate >= 12.0 ? 12.0 : 6.0;
}

std::string controlModeFor(const std::string& std_, const std::string& mode, int width) {
  if (std_ == "80211a") return mode;
  for (const ModeEntry& e : modeTable(std_, width))
    if (e.mode == mode) return "OfdmRate" + std::to_string(static_cast<int>(controlRateMbps(std_, e.rateMbps))) + "Mbps";
  throw std::invalid_argument("mode " + mode + " is not valid for " + std_ + " at " + std::to_string(width) + " MHz");
}

double frameAirtimeUs(const std::string& std_, double rate, int payload, bool rtscts) {
  const double sifs = 16.0, difs = 34.0, backoff = 7.5 * 9.0, pre = preambleUs(std_);
  const double macBytes = (std_ == "80211a" ? 24 : 26) + 8 + 20 + 8 + 4;  // MAC hdr + LLC + IP + UDP + FCS
  const double data = pre + (macBytes + payload) * 8.0 / rate;
  const double cr = controlRateMbps(std_, rate), cpre = 20.0;  // control frames are legacy OFDM: 20 us preamble
  const double ack = cpre + 14.0 * 8.0 / cr;
  double t = difs + backoff + data + sifs + ack;
  if (rtscts) t += (cpre + 20.0 * 8.0 / cr) + sifs + (cpre + 14.0 * 8.0 / cr) + sifs;
  return t;
}

BandPlan planBand(const std::vector<LinkBudgetRow>& rows, const ModelParams& mp, Band band, double target) {
  const BandParams& bp = band == Band::L ? mp.L : mp.Ku;
  BandPlan plan;
  plan.band = band;
  plan.table = modeTable(bp.standard, static_cast<int>(bp.widthMHz));
  int fixed = static_cast<int>(plan.table.size()) - 1;
  bool have = false;
  for (const LinkBudgetRow& r : rows) {
    if (r.band != band) continue;
    LinkPlan lp;
    lp.step = r.step; lp.i = r.i; lp.j = r.j; lp.snrDb = r.snrDb;
    const double kDb = r.touchesUav ? mp.kUavDb : mp.kShipShipDb;
    const double m = prop::nakagamiM(kDb);
    for (int e = static_cast<int>(plan.table.size()) - 1; e >= 0; --e) {
      const double out = mp.fading ? prop::fadingOutageProb(r.snrDb, plan.table[e].reqSnrDb, m)
                                   : (r.snrDb < plan.table[e].reqSnrDb ? 1.0 : 0.0);
      if (out <= target) { lp.bestEntry = e; break; }
    }
    lp.rateMbps = lp.bestEntry >= 0 ? plan.table[lp.bestEntry].rateMbps : 0.0;
    const int eff = std::max(lp.bestEntry, 0);
    if (lp.bestEntry < 0) plan.anyUnusable = true;
    if (!have || eff < fixed || (eff == fixed && lp.snrDb < plan.limiting.snrDb)) { fixed = eff; plan.limiting = lp; have = true; }
    plan.links.push_back(lp);
  }
  plan.fixedEntry = have ? fixed : 0;
  return plan;
}

void applyAutoMode(BandParams& bp, const BandPlan& plan) {
  if (!bp.autoMode) return;
  const ModeEntry& e = plan.table.at(plan.fixedEntry);
  bp.mode = e.mode;
  bp.reqSnrDb = e.reqSnrDb;
  bp.reqSnrSource = "rate planner (" + e.mode + ")";
  bp.autoMode = false;
}

namespace {

double fixedRateOf(const BandParams& bp, const BandPlan& plan, const LinkPlan& l) {
  // Fixed mode: usable only if the link supports the mode's required SNR within the outage target.
  const int idx = [&] {
    for (size_t e = 0; e < plan.table.size(); ++e)
      if (plan.table[e].mode == bp.mode) return static_cast<int>(e);
    throw std::invalid_argument("mode " + bp.mode + " is not valid for " + bp.standard + " at " +
                                std::to_string(static_cast<int>(bp.widthMHz)) + " MHz");
  }();
  return l.bestEntry >= idx ? plan.table[idx].rateMbps : 0.0;
}

}  // namespace

std::vector<ShipEstimate> estimateKu(const Scenario& sc, const ModelParams& mp, const BandPlan& plan, const PlanTraffic& t) {
  std::vector<ShipEstimate> out(sc.nShips);
  for (int s = 0; s < sc.nShips; ++s) {
    out[s].ship = s;
    out[s].offeredMbps = t.dataOfferedMbps;
    out[s].minMbps = std::numeric_limits<double>::infinity();
    for (int k = 0; k < sc.nSteps; ++k) {
      double best = 0;  // best ship->UAV Ku link at this step
      for (const LinkPlan& l : plan.links) {
        if (l.step != k || l.i != s || !sc.isUav(l.j)) continue;
        const double rate = t.adaptive ? l.rateMbps : fixedRateOf(mp.Ku, plan, l);
        if (rate <= 0) continue;
        const double cap = t.dataPktSize * 8.0 / frameAirtimeUs(mp.Ku.standard, rate, t.dataPktSize, t.rtscts);
        best = std::max(best, cap);
      }
      if (best < out[s].minMbps) { out[s].minMbps = best; out[s].worstStep = k; }
    }
    if (!std::isfinite(out[s].minMbps)) out[s].minMbps = 0;
  }
  return out;
}

std::vector<ShipEstimate> estimateL(const Scenario& sc, const ModelParams& mp, const BandPlan& plan, const PlanTraffic& t) {
  std::vector<ShipEstimate> out(sc.nShips);
  const int n = sc.nNodes;
  const double offeredMbps = t.telemetryBytes * 8.0 / t.telemetryGapUs;  // train pacing: bits per us = Mbps
  for (int s = 0; s < sc.nShips; ++s) {
    out[s].ship = s;
    out[s].offeredMbps = offeredMbps;
    out[s].minMbps = std::numeric_limits<double>::infinity();
    for (int k = 0; k < sc.nSteps; ++k) {
      std::map<std::pair<int, int>, double> rate;  // undirected link -> PHY rate
      std::vector<std::vector<int>> adj(n);
      for (const LinkPlan& l : plan.links) {
        if (l.step != k) continue;
        const double r = t.adaptive ? l.rateMbps : fixedRateOf(mp.L, plan, l);
        rate[{l.i, l.j}] = rate[{l.j, l.i}] = r;
        adj[l.i].push_back(l.j);
        adj[l.j].push_back(l.i);
      }
      for (auto& a : adj) std::sort(a.begin(), a.end());
      std::vector<int> prev(n, -1), dist(n, -1);
      std::queue<int> q;
      dist[s] = 0; q.push(s);
      while (!q.empty()) {
        const int u = q.front(); q.pop();
        for (int v : adj[u]) if (dist[v] < 0) { dist[v] = dist[u] + 1; prev[v] = u; q.push(v); }
      }
      double chanUs = 0, bytes = 0;
      int dests = 0, unusable = 0;
      for (int d = 0; d < n; ++d) {
        if (d == s || dist[d] < 0) continue;
        double path = 0;
        bool broken = false;
        for (int v = d; v != s; v = prev[v]) {
          const double r = rate[{prev[v], v}];
          if (r <= 0) { broken = true; break; }
          path += t.telemetryBurstPkts * frameAirtimeUs(mp.L.standard, r, t.telemetryBytes, t.rtscts);
        }
        ++dests;
        if (broken) { ++unusable; continue; }  // those packets are lost; only deliverable bytes count
        chanUs += path;
        bytes += double(t.telemetryBurstPkts) * t.telemetryBytes;
      }
      double mbps = 0;
      if (bytes > 0) {
        const double trainUs = dests * t.telemetryBurstPkts * t.telemetryGapUs;  // the train is paced for ALL destinations
        mbps = bytes * 8.0 / std::max(chanUs, trainUs);  // bits per us = Mbps
      }
      if (mbps < out[s].minMbps) { out[s].minMbps = mbps; out[s].worstStep = k; out[s].unusableDests = unusable; }
    }
    if (!std::isfinite(out[s].minMbps)) out[s].minMbps = 0;
  }
  return out;
}

void writePlanCsv(const std::string& path, const std::vector<LinkBudgetRow>& rows, const ModelParams& mp, double target) {
  const std::filesystem::path fp(path);
  if (fp.has_parent_path()) std::filesystem::create_directories(fp.parent_path());
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << "step,band,i,j,snr_db,mode,rate_mbps,req_snr_db,outage_prob,usable,selected\n";
  char buf[320];
  for (const LinkBudgetRow& r : rows) {
    const BandParams& bp = r.band == Band::L ? mp.L : mp.Ku;
    const std::vector<ModeEntry> table = modeTable(bp.standard, static_cast<int>(bp.widthMHz));
    const double m = prop::nakagamiM(r.touchesUav ? mp.kUavDb : mp.kShipShipDb);
    std::vector<double> out(table.size());
    int best = -1;
    for (size_t e = 0; e < table.size(); ++e) {
      out[e] = mp.fading ? prop::fadingOutageProb(r.snrDb, table[e].reqSnrDb, m) : (r.snrDb < table[e].reqSnrDb ? 1.0 : 0.0);
      if (out[e] <= target) best = static_cast<int>(e);
    }
    for (size_t e = 0; e < table.size(); ++e) {
      std::snprintf(buf, sizeof buf, "%d,%s,%d,%d,%.2f,%s,%.2f,%.1f,%.6f,%d,%d\n", r.step, bandName(r.band), r.i, r.j, r.snrDb,
                    table[e].mode.c_str(), table[e].rateMbps, table[e].reqSnrDb, out[e], out[e] <= target ? 1 : 0,
                    static_cast<int>(e) == best ? 1 : 0);
      f << buf;
    }
  }
}

double minTargetAllLinksUsable(const std::vector<LinkBudgetRow>& rows, const ModelParams& mp, Band band, LinkBudgetRow* worst) {
  const BandParams& bp = band == Band::L ? mp.L : mp.Ku;
  const ModeEntry lowest = modeTable(bp.standard, static_cast<int>(bp.widthMHz)).front();
  double need = 0;
  bool have = false;
  for (const LinkBudgetRow& r : rows) {
    if (r.band != band) continue;
    const double m = prop::nakagamiM(r.touchesUav ? mp.kUavDb : mp.kShipShipDb);
    const double o = mp.fading ? prop::fadingOutageProb(r.snrDb, lowest.reqSnrDb, m) : (r.snrDb < lowest.reqSnrDb ? 1.0 : 0.0);
    if (!have || o > need) {
      need = o;
      have = true;
      if (worst) *worst = r;
    }
  }
  return need;
}

std::vector<SweepRow> sweepTargets(const Scenario& sc, const ModelParams& mpPre, const std::vector<LinkBudgetRow>& rows,
                                   const PlanTraffic& t, const NetworkOptions& opt, const std::vector<double>& grid) {
  std::vector<SweepRow> out;
  for (double target : grid) {
    ModelParams mp = mpPre;
    const BandPlan l = planBand(rows, mp, Band::L, target), ku = planBand(rows, mp, Band::Ku, target);
    applyAutoMode(mp.L, l);
    applyAutoMode(mp.Ku, ku);
    const auto kuEst = estimateKu(sc, mp, ku, t), lEst = estimateL(sc, mp, l, t);
    SweepRow sr;
    sr.target = target;
    for (int s = 0; s < sc.nShips; ++s) {
      sr.kuOk.push_back(kuEst[s].minMbps > opt.kuTargetMbps && kuEst[s].offeredMbps > opt.kuTargetMbps);
      sr.lOk.push_back(lEst[s].minMbps > opt.lTargetMbps && lEst[s].offeredMbps > opt.lTargetMbps);
    }
    out.push_back(sr);
  }
  return out;
}

void printTargetSweep(std::ostream& os, const std::vector<SweepRow>& sweep, const NetworkOptions& opt) {
  os << "[plan] --rateOutageTarget sweep (per-attempt outage allowed on any link; ETX per hop ~ 1/(1-target)):\n";
  const SweepRow* firstAll = nullptr;
  const SweepRow* best = nullptr;
  int bestScore = -1;
  char buf[256];
  for (const SweepRow& r : sweep) {
    int ku = 0, l = 0;
    std::string bad;
    for (size_t s = 0; s < r.kuOk.size(); ++s) {
      ku += r.kuOk[s];
      l += r.lOk[s];
      if (!r.kuOk[s] || !r.lOk[s]) bad += " " + std::to_string(s);
    }
    const int n = static_cast<int>(r.kuOk.size());
    std::snprintf(buf, sizeof buf, "[plan]   target %-6.3g Ku ok %d/%d  L ok %d/%d  %s%s", r.target, ku, n, l, n,
                  ku == n && l == n ? "ALL SHIPS OK" : "ships not ok:", ku == n && l == n ? "" : bad.c_str());
    os << buf << (r.target == opt.rateOutageTarget ? "   <- current" : "") << "\n";
    if (ku == n && l == n && !firstAll) firstAll = &r;
    if (ku + l > bestScore) { bestScore = ku + l; best = &r; }
  }
  if (firstAll) {
    std::snprintf(buf, sizeof buf, "[plan]   smallest tested target with every ship ok on both bands: %.3g", firstAll->target);
    os << buf << "\n";
  } else if (best) {
    std::snprintf(buf, sizeof buf, "[plan]   no tested target makes every ship ok; closest: %.3g (%d of %d ship-band checks)", best->target,
                  bestScore, 2 * static_cast<int>(best->kuOk.size()));
    os << buf << "\n";
  }
}

void printPlanReport(std::ostream& os, const Scenario& sc, const ModelParams& mp, const BandPlan& l,
                     const BandPlan& ku, const std::vector<ShipEstimate>& kuEst,
                     const std::vector<ShipEstimate>& lEst, const PlanTraffic& t, const NetworkOptions& opt) {
  char buf[256];
  os << "[plan] rate planner (estimates: one active sender, no aggregation; the simulation is the verdict)\n";
  for (const BandPlan* p : {&l, &ku}) {
    const BandParams& bp = p->band == Band::L ? mp.L : mp.Ku;
    if (p->empty()) { os << "[plan]   " << bp.name << ": no links\n"; continue; }
    const ModeEntry& fx = p->table.at(p->fixedEntry);
    std::snprintf(buf, sizeof buf, "[plan]   %-2s %s %d MHz: weakest link supports <= %s (%.1f Mbps PHY) at outage <= %.3g; limited by "
                  "%d-%d at step %d (SNR %.1f dB)%s", bp.name.c_str(), bp.standard.c_str(), static_cast<int>(bp.widthMHz),
                  fx.mode.c_str(), fx.rateMbps, opt.rateOutageTarget, p->limiting.i, p->limiting.j, p->limiting.step,
                  p->limiting.snrDb, p->anyUnusable ? "  *** some link cannot sustain even the lowest mode ***" : "");
    os << buf << "\n";
    os << "[plan]   " << bp.name << " configured mode: " << bp.mode << " (" << (t.adaptive ? "rateAdapt=ideal: per-link rates apply" : "fixed rate") << ")\n";
  }
  os << "[plan]   per-ship estimated sustainable rate vs objective (" << (t.adaptive ? "per-link adaptive" : "configured fixed mode") << "):\n";
  for (int s = 0; s < sc.nShips; ++s) {
    const ShipEstimate& k = kuEst[s];
    const ShipEstimate& e = lEst[s];
    const bool kuOk = k.minMbps > opt.kuTargetMbps && k.offeredMbps > opt.kuTargetMbps;
    const bool lOk = e.minMbps > opt.lTargetMbps && e.offeredMbps > opt.lTargetMbps;
    std::snprintf(buf, sizeof buf, "[plan]     ship %2d  Ku est %7.1f Mbps (offered %.1f, target %.2f) %-8s  L est %6.2f Mbps (offered %.2f, target %.1f) %s%s",
                  s, k.minMbps, k.offeredMbps, opt.kuTargetMbps, kuOk ? "ok" : "UNLIKELY", e.minMbps, e.offeredMbps,
                  opt.lTargetMbps, lOk ? "ok" : "UNLIKELY",
                  e.unusableDests ? (" [" + std::to_string(e.unusableDests) + " dest(s) behind a link below the mode requirement]").c_str() : "");
    os << buf << "\n";
  }
}

}  // namespace uavmesh
