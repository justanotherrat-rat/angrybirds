#include "fading_model.h"

#include <algorithm>
#include <cmath>

namespace uavmesh {

NS_OBJECT_ENSURE_REGISTERED(SeaFadingLossModel);

ns3::TypeId SeaFadingLossModel::GetTypeId() {
  static ns3::TypeId tid = ns3::TypeId("uavmesh::SeaFadingLossModel")
                               .SetParent<ns3::PropagationLossModel>()
                               .SetGroupName("Propagation")
                               .AddConstructor<SeaFadingLossModel>();
  return tid;
}

SeaFadingLossModel::SeaFadingLossModel() { m_rv = ns3::CreateObject<ns3::GammaRandomVariable>(); }

void SeaFadingLossModel::Configure(double mShipShip, double mUav,
                                   std::vector<ns3::Ptr<ns3::MobilityModel>> uavs) {
  m_shipShipM = mShipShip;
  m_uavM = mUav;
  m_uavs = std::move(uavs);
}

double SeaFadingLossModel::DoCalcRxPower(double txPowerDbm, ns3::Ptr<ns3::MobilityModel> a,
                                         ns3::Ptr<ns3::MobilityModel> b) const {
  auto isUav = [&](const ns3::Ptr<ns3::MobilityModel>& x) {
    return std::find(m_uavs.begin(), m_uavs.end(), x) != m_uavs.end();
  };
  const double m = (isUav(a) || isUav(b)) ? m_uavM : m_shipShipM;
  if (m > 1.0e3) return txPowerDbm;  // K so large that the channel is effectively unfaded
  const double meanW = std::pow(10.0, (txPowerDbm - 30.0) / 10.0);
  // Gamma(alpha = m, beta = mean / m) has mean exactly meanW.
  const double drawnW = std::max(m_rv->GetValue(m, meanW / m), 1.0e-40);
  return 10.0 * std::log10(drawnW) + 30.0;
}

int64_t SeaFadingLossModel::DoAssignStreams(int64_t stream) {
  m_rv->SetStream(stream);
  return 1;
}

}  // namespace uavmesh
