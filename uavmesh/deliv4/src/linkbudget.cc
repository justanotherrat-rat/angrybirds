#include "linkbudget.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>

namespace uavmesh {

std::vector<LinkBudgetRow> computeLinkBudget(const Scenario& sc, const ModelParams& mp) {
  std::vector<LinkBudgetRow> out;
  out.reserve(sc.edges.size());
  for (const Edge& e : sc.edges) {
    if (!mp.useUav && (sc.isUav(e.i) || sc.isUav(e.j))) continue;  // ships-only baseline
    const BandParams& bp = e.band == Band::L ? mp.L : mp.Ku;
    const Vec3& a = sc.pos[e.step][e.i];
    const Vec3& b = sc.pos[e.step][e.j];
    const bool uavI = sc.isUav(e.i), uavJ = sc.isUav(e.j);
    // Same derivation as the old program: horizontal range from the 3D link distance.
    const double horiz = std::sqrt(std::max(e.distM * e.distM - (a.z - b.z) * (a.z - b.z), 1.0));

    LinkBudgetRow r;
    r.step = e.step; r.i = e.i; r.j = e.j; r.band = e.band;
    r.touchesUav = uavI || uavJ;
    r.distKm = e.distM / 1000.0;
    r.h1M = a.z; r.h2M = b.z;
    const prop::TwoRayResult tr = prop::twoRayLoss(a.z, b.z, horiz, bp.freqGHz, mp.sea);
    r.fsplDb = tr.fsplDb;
    r.twoRayDb = tr.totalLossDb;

    const double gi = uavI ? bp.gainUavDbi : bp.gainShipDbi, gj = uavJ ? bp.gainUavDbi : bp.gainShipDbi;
    if (e.band == Band::Ku) {
      auto end = [&](bool uav, double gain) {
        return prop::meanPointingLossDb(uav ? mp.pointing.sigmaUavDeg : mp.pointing.sigmaShipDeg, gain,
                                        mp.pointing.coeffDb, mp.pointing.capDb, mp.pointing.beamK);
      };
      r.pointLossDb = end(uavI, gi) + end(uavJ, gj);
    }
    const double txI = uavI ? bp.txUavDbm : bp.txShipDbm, txJ = uavJ ? bp.txUavDbm : bp.txShipDbm;
    const double rxIJ = txI + gi + gj - r.twoRayDb - r.pointLossDb;
    const double rxJI = txJ + gi + gj - r.twoRayDb - r.pointLossDb;
    r.rxDbm = std::min(rxIJ, rxJI);
    r.snrDb = r.rxDbm - prop::noiseFloorDbm(bp.widthMHz, mp.noiseFigureDb, mp.noiseDensityDbmHz);
    r.requiredSnrDb = bp.reqSnrDb;
    r.marginDb = r.snrDb - r.requiredSnrDb;
    if (mp.fading) {
      const double kDb = (uavI || uavJ) ? mp.kUavDb : mp.kShipShipDb;
      r.outageProb = prop::fadingOutageProb(r.snrDb, r.requiredSnrDb, prop::nakagamiM(kDb));
    } else {
      r.outageProb = r.snrDb < r.requiredSnrDb ? 1.0 : 0.0;
    }
    out.push_back(r);
  }
  return out;
}

void writeLinkBudgetCsv(const std::string& path, const std::vector<LinkBudgetRow>& rows) {
  const std::filesystem::path p(path);
  if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path());
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << "step,i,j,band,dist_km,h1_m,h2_m,fspl_db,two_ray_db,point_loss_db,rx_dbm,snr_db,outage_prob\n";
  char buf[512];
  for (const auto& r : rows) {
    std::snprintf(buf, sizeof buf, "%d,%d,%d,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.6f\n", r.step, r.i,
                  r.j, bandName(r.band), r.distKm, r.h1M, r.h2M, r.fsplDb, r.twoRayDb, r.pointLossDb,
                  r.rxDbm, r.snrDb, r.outageProb);
    f << buf;
  }
}

MarginReport printStartupMarginReport(std::ostream& os, const std::vector<LinkBudgetRow>& rows,
                                      const ModelParams& mp) {
  MarginReport rep;
  os << "[linkbudget] start-up margin report (step 0, mean SNR, no fading)\n";
  for (const BandParams* bp : {&mp.L, &mp.Ku})
    os << "[linkbudget]   " << bp->name << ": " << bp->standard << " " << bp->mode << " " << bp->widthMHz
       << " MHz, noise floor "
       << prop::noiseFloorDbm(bp->widthMHz, mp.noiseFigureDb, mp.noiseDensityDbmHz)
       << " dBm, required SNR " << bp->reqSnrDb << " dB from " << bp->reqSnrSource << "\n";
  os << "[linkbudget]   (each doubling of channel width raises the noise floor by 3 dB)\n";
  char buf[256];
  for (const auto& r : rows) {
    if (r.step != 0) continue;
    ++rep.links;
    const bool neg = r.marginDb < 0, weak = r.rxDbm < mp.rxMinDbm;
    rep.negativeMargin += neg;
    rep.belowRxMin += weak;
    std::snprintf(buf, sizeof buf, "[linkbudget]   %-2s %2d-%-2d %7.2f km  rx %8.2f dBm  SNR %6.2f dB  req %5.1f dB  margin %+7.2f dB",
                  bandName(r.band), r.i, r.j, r.distKm, r.rxDbm, r.snrDb, r.requiredSnrDb, r.marginDb);
    os << buf;
    if (neg) os << "  *** NEGATIVE MARGIN: link will not work at this mode/width ***";
    if (weak) os << "  *** rx below " << mp.rxMinDbm << " dBm objective ***";
    os << "\n";
  }
  if (rep.negativeMargin)
    os << "[linkbudget] WARNING: " << rep.negativeMargin << " of " << rep.links
       << " step-0 links have NEGATIVE margin\n";
  if (rep.belowRxMin)
    os << "[linkbudget] WARNING: " << rep.belowRxMin << " step-0 links are below the " << mp.rxMinDbm
       << " dBm received-signal objective\n";
  return rep;
}

}  // namespace uavmesh
