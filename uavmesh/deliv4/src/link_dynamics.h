// Continuous link-loss refresh: every refreshS seconds recompute each active link's loss from the
// live (interpolated) node positions, add Ku pointing loss, and fade links in/out over rampS seconds
// when the LoS graph (links.csv) says they appear/disappear. Port of the old RefreshLoss(), but with
// no global state and reproducible RNG streams.
#pragma once
#include <map>
#include <set>
#include <tuple>
#include <vector>

#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "params.h"
#include "scenario.h"

namespace uavmesh {

class LinkDynamics {
 public:
  LinkDynamics(const Scenario& sc, const ModelParams& mp, const NetworkOptions& opt,
               ns3::NodeContainer nodes, ns3::Ptr<ns3::MatrixPropagationLossModel> lossL,
               ns3::Ptr<ns3::MatrixPropagationLossModel> lossKu, double simTimeS);
  void Start();  // schedule the first refresh at t = 0
  // Step index active at time t (clamped to the last step).
  int StepAt(double tS) const;

 private:
  using LinkKey = std::tuple<uint32_t, uint32_t, bool>;  // (i < j, isKu)
  struct PointState {
    double e[4] = {0, 0, 0, 0};  // (x, y) at node i's dish then node j's dish
    double lastT = -1.0;
  };
  void Refresh();
  double UpdatePointingLoss(const LinkKey& key, double now);

  const Scenario& m_sc;
  ModelParams m_mp;
  NetworkOptions m_opt;
  ns3::NodeContainer m_nodes;
  ns3::Ptr<ns3::MatrixPropagationLossModel> m_lossL, m_lossKu;
  double m_simTime;
  std::vector<std::set<LinkKey>> m_target;  // per step: pairs that should have LoS
  std::map<LinkKey, bool> m_on;
  std::map<LinkKey, double> m_transitionT;
  std::map<LinkKey, PointState> m_point;
  ns3::Ptr<ns3::NormalRandomVariable> m_rv;
  int m_lastLoggedStep = -1;
  static constexpr double kNoLinkDb = 250.0;
};

}  // namespace uavmesh
