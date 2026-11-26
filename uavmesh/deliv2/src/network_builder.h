// Nodes, mobility, two independent Wi-Fi channels (L, Ku) and the radios on them.
#pragma once
#include <vector>

#include "ns3/core-module.h"
#include "ns3/mobility-module.h"
#include "ns3/network-module.h"
#include "ns3/propagation-module.h"
#include "ns3/wifi-module.h"
#include "params.h"
#include "scenario.h"

namespace uavmesh {

struct RadioNetwork {
  ns3::NodeContainer nodes;  // ships 0..nShips-1, then the UAV(s)
  ns3::NodeContainer ships;
  ns3::NodeContainer uavs;
  ns3::Ptr<ns3::MatrixPropagationLossModel> lossL, lossKu;
  ns3::NetDeviceContainer devL, devKu;  // indexed by node, same order as `nodes`
};

// Throws std::runtime_error on invalid Wi-Fi configuration.
RadioNetwork BuildRadioNetwork(const Scenario& sc, const ModelParams& mp, const NetworkOptions& opt);

}  // namespace uavmesh
