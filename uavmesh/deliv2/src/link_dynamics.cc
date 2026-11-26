#include "link_dynamics.h"

#include <algorithm>
#include <cmath>
#include <iostream>

#include "propagation.h"

namespace uavmesh {

LinkDynamics::LinkDynamics(const Scenario& sc, const ModelParams& mp, const NetworkOptions& opt,
                           ns3::NodeContainer nodes, ns3::Ptr<ns3::MatrixPropagationLossModel> lossL,
                           ns3::Ptr<ns3::MatrixPropagationLossModel> lossKu, double simTimeS)
    : m_sc(sc), m_mp(mp), m_opt(opt), m_nodes(nodes), m_lossL(lossL), m_lossKu(lossKu), m_simTime(simTimeS) {
  m_target.assign(sc.nSteps, {});
  for (const Edge& e : sc.edges) {
    if (!mp.useUav && (sc.isUav(e.i) || sc.isUav(e.j))) continue;  // ships-only baseline
    m_target[e.step].insert({static_cast<uint32_t>(e.i), static_cast<uint32_t>(e.j), e.band == Band::Ku});
  }
  m_rv = ns3::CreateObject<ns3::NormalRandomVariable>();
  m_rv->SetStream(5000);  // fixed stream: same seed + run => same pointing-error sequence
}

int LinkDynamics::StepAt(double tS) const {
  return std::min(static_cast<int>(tS / m_sc.stepS), m_sc.nSteps - 1);
}

void LinkDynamics::Start() { ns3::Simulator::Schedule(ns3::Seconds(0.0), &LinkDynamics::Refresh, this); }

// Advances the link's two-ended 2-axis Gauss-Markov pointing error to `now`, returns total loss (dB).
// x' = rho x + sqrt(1 - rho^2) sigma N(0,1), rho = exp(-dt / tau): stationary std stays exactly sigma.
double LinkDynamics::UpdatePointingLoss(const LinkKey& key, double now) {
  const PointingParams& pp = m_mp.pointing;
  if (pp.sigmaShipDeg <= 0.0 && pp.sigmaUavDeg <= 0.0) return 0.0;
  const uint32_t ends[2] = {std::get<0>(key), std::get<1>(key)};
  double sigma[2], gain[2];
  for (int k = 0; k < 2; ++k) {
    const bool uav = m_sc.isUav(static_cast<int>(ends[k]));
    sigma[k] = uav ? pp.sigmaUavDeg : pp.sigmaShipDeg;
    gain[k] = uav ? m_mp.Ku.gainUavDbi : m_mp.Ku.gainShipDbi;
  }
  PointState& st = m_point[key];
  if (st.lastT < 0.0) {
    for (int a = 0; a < 4; ++a) st.e[a] = sigma[a / 2] * m_rv->GetValue();
  } else {
    const double rho = std::exp(-std::max(0.0, now - st.lastT) / pp.tauS);
    const double q = std::sqrt(std::max(0.0, 1.0 - rho * rho));
    for (int a = 0; a < 4; ++a) st.e[a] = rho * st.e[a] + q * sigma[a / 2] * m_rv->GetValue();
  }
  st.lastT = now;
  double loss = 0.0;
  for (int k = 0; k < 2; ++k)
    loss += prop::pointingLossDb(std::hypot(st.e[2 * k], st.e[2 * k + 1]), gain[k], pp.coeffDb, pp.capDb, pp.beamK);
  return loss;
}

void LinkDynamics::Refresh() {
  const double now = ns3::Simulator::Now().GetSeconds();
  const int step = StepAt(now);
  const std::set<LinkKey>& target = m_target[step];

  // touch = should be on now, was on a moment ago (catch removals), or still mid-fade
  // (one extra refresh of grace so a fade-out reaches its terminal value).
  std::set<LinkKey> touch = target;
  for (const auto& kv : m_on)
    if (kv.second) touch.insert(kv.first);
  for (const auto& kv : m_transitionT)
    if (now - kv.second < m_opt.rampS + m_opt.refreshS) touch.insert(kv.first);

  int nOnL = 0, nOnKu = 0;
  for (const LinkKey& key : touch) {
    const uint32_t i = std::get<0>(key), j = std::get<1>(key);
    const bool isKu = std::get<2>(key);
    const bool shouldBeOn = target.count(key) > 0;
    const bool wasOn = m_on.count(key) ? m_on[key] : false;
    if (shouldBeOn != wasOn) {
      m_transitionT[key] = now;  // (re)start the fade from this moment
      m_on[key] = shouldBeOn;
    }
    auto mi = m_nodes.Get(i)->GetObject<ns3::MobilityModel>();
    auto mj = m_nodes.Get(j)->GetObject<ns3::MobilityModel>();
    const ns3::Vector pi = mi->GetPosition(), pj = mj->GetPosition();
    const double dist = std::hypot(pi.x - pj.x, pi.y - pj.y);
    const BandParams& bp = isKu ? m_mp.Ku : m_mp.L;
    const double pointLoss = isKu ? UpdatePointingLoss(key, now) : 0.0;
    const double physicalLoss = prop::twoRayLoss(pi.z, pj.z, dist, bp.freqGHz, m_mp.sea).totalLossDb + pointLoss;

    const double tSince = now - (m_transitionT.count(key) ? m_transitionT.at(key) : -1e9);
    double loss;
    if (tSince < m_opt.rampS) {
      // mid-fade: blend linearly in dB between "inaudible" and the physical loss
      const double frac = std::clamp(tSince / m_opt.rampS, 0.0, 1.0);
      const double from = shouldBeOn ? kNoLinkDb : physicalLoss;
      const double to = shouldBeOn ? physicalLoss : kNoLinkDb;
      loss = from + (to - from) * frac;
    } else {
      loss = shouldBeOn ? physicalLoss : kNoLinkDb;
    }
    (isKu ? m_lossKu : m_lossL)->SetLoss(mi, mj, loss, true);
    if (shouldBeOn) (isKu ? nOnKu : nOnL)++;
  }

  if (step != m_lastLoggedStep) {
    m_lastLoggedStep = step;
    std::cout << "[links] t=" << now << " s, step " << step << ": " << nOnL << " L + " << nOnKu
              << " Ku links in the LoS graph (" << touch.size() << " tracked)\n";
  }
  if (now + m_opt.refreshS < m_simTime)
    ns3::Simulator::Schedule(ns3::Seconds(m_opt.refreshS), &LinkDynamics::Refresh, this);
}

}  // namespace uavmesh
