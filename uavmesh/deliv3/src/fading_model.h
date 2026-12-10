// Per-packet small-scale fading (unit-mean Nakagami-m power), chained after the matrix loss model.
#pragma once
#include <vector>

#include "ns3/mobility-module.h"
#include "ns3/propagation-module.h"

namespace uavmesh {

class SeaFadingLossModel : public ns3::PropagationLossModel {
 public:
  static ns3::TypeId GetTypeId();
  SeaFadingLossModel();
  // mShipShip: m for links between two ships; mUav: m for links touching any UAV mobility model.
  void Configure(double mShipShip, double mUav, std::vector<ns3::Ptr<ns3::MobilityModel>> uavs);

 private:
  double DoCalcRxPower(double txPowerDbm, ns3::Ptr<ns3::MobilityModel> a,
                       ns3::Ptr<ns3::MobilityModel> b) const override;
  int64_t DoAssignStreams(int64_t stream) override;

  double m_shipShipM = 1.0, m_uavM = 1.0;
  std::vector<ns3::Ptr<ns3::MobilityModel>> m_uavs;
  ns3::Ptr<ns3::GammaRandomVariable> m_rv;
};

}  // namespace uavmesh
