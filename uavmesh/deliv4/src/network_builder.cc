#include "network_builder.h"

#include <stdexcept>

#include "fading_model.h"
#include "rate_planner.h"

namespace uavmesh {
using namespace ns3;

namespace {

WifiStandard StandardFromString(const std::string& s) {
  if (s == "80211a") return WIFI_STANDARD_80211a;
  if (s == "80211n") return WIFI_STANDARD_80211n;
  if (s == "80211ac") return WIFI_STANDARD_80211ac;
  if (s == "80211ax") return WIFI_STANDARD_80211ax;
  throw std::runtime_error("unknown Wi-Fi standard '" + s + "'");
}

// Fixed-rate by default (so results reflect the loss model and MAC, not the rate controller);
// control frames use the same mode as data. rateAdapt=ideal switches to ns-3's IdealWifiManager.
WifiHelper MakeWifi(const BandParams& bp, const NetworkOptions& opt) {
  WifiHelper w;
  w.SetStandard(StandardFromString(bp.standard));
  if (opt.rateAdapt == "ideal") {
    w.SetRemoteStationManager("ns3::IdealWifiManager");
  } else {
    // Control frames (RTS/CTS/ACK): 802.11a uses the data mode; HT/VHT/HE use the highest legacy rate not above it.
    // (ns-3 fails the RTS/CTS exchange completely with e.g. VhtMcs0 at 20 MHz as the control mode.)
    w.SetRemoteStationManager("ns3::ConstantRateWifiManager", "DataMode", StringValue(bp.mode), "ControlMode",
                              StringValue(controlModeFor(bp.standard, bp.mode, static_cast<int>(bp.widthMHz))));
  }
  return w;
}

void SetPhy(YansWifiPhyHelper& p, Ptr<YansWifiChannel> ch, const BandParams& bp, double txDbm, double gain,
            double nf, double minRssiDbm) {
  p.SetChannel(ch);
  if (bp.standard != "80211a" || bp.widthMHz != 20) {
    // The custom loss model ignores the carrier, so the band label only fixes the PHY layout.
    p.Set("ChannelSettings", StringValue("{0, " + std::to_string(static_cast<int>(bp.widthMHz)) + ", BAND_5GHZ, 0}"));
  }
  p.Set("TxPowerStart", DoubleValue(txDbm));
  p.Set("TxPowerEnd", DoubleValue(txDbm));
  p.Set("TxGain", DoubleValue(gain));
  p.Set("RxGain", DoubleValue(gain));
  p.Set("RxNoiseFigure", DoubleValue(nf));
  // ns-3 defaults (CCA -82 dBm, preamble detection MinimumRssi -82 dBm) silently kill links the
  // -100 dBm received-signal objective says must work, so lower all three thresholds together.
  p.Set("RxSensitivity", DoubleValue(minRssiDbm));
  p.Set("CcaSensitivity", DoubleValue(minRssiDbm));
  p.SetPreambleDetectionModel("ns3::ThresholdPreambleDetectionModel", "Threshold", DoubleValue(4.0),
                              "MinimumRssi", DoubleValue(minRssiDbm));
}

}  // namespace

RadioNetwork BuildRadioNetwork(const Scenario& sc, const ModelParams& mp, const NetworkOptions& opt) {
  RadioNetwork net;
  net.nodes.Create(sc.nNodes);
  for (int n = 0; n < sc.nNodes; ++n) (sc.isUav(n) ? net.uavs : net.ships).Add(net.nodes.Get(n));

  if (opt.rtscts) {
    Config::SetDefault("ns3::WifiRemoteStationManager::RtsCtsThreshold", UintegerValue(0));
  }

  // Positions: one waypoint per LoS snapshot, linearly interpolated in between. Connectivity comes
  // only from the loss matrices (LinkDynamics), never from ns-3 computing loss from these positions.
  MobilityHelper mob;
  mob.SetMobilityModel("ns3::WaypointMobilityModel");
  mob.Install(net.nodes);
  for (int n = 0; n < sc.nNodes; ++n) {
    auto wp = net.nodes.Get(n)->GetObject<WaypointMobilityModel>();
    for (int s = 0; s < sc.nSteps; ++s) {
      const Vec3& p = sc.pos[s][n];
      wp->AddWaypoint(Waypoint(Seconds(s * sc.stepS), Vector(p.x, p.y, p.z)));
    }
  }

  std::vector<Ptr<MobilityModel>> uavMob;
  for (uint32_t u = 0; u < net.uavs.GetN(); ++u) uavMob.push_back(net.uavs.Get(u)->GetObject<MobilityModel>());

  int64_t fadeStream = 3000;
  auto makeChannel = [&](Ptr<MatrixPropagationLossModel>& lossOut) {
    Ptr<YansWifiChannel> ch = CreateObject<YansWifiChannel>();
    lossOut = CreateObject<MatrixPropagationLossModel>();
    lossOut->SetDefaultLoss(250.0);  // any pair never explicitly set is "no LoS"
    ch->SetPropagationLossModel(lossOut);
    if (mp.fading) {
      // Chained AFTER the matrix loss: sees the mean (two-ray + pointing) power and spreads packets
      // around it. One instance per channel, so the bands fade independently.
      Ptr<SeaFadingLossModel> fade = CreateObject<SeaFadingLossModel>();
      fade->Configure(prop::nakagamiM(mp.kShipShipDb), prop::nakagamiM(mp.kUavDb), uavMob);
      fade->AssignStreams(fadeStream++);
      lossOut->SetNext(fade);
    }
    // 1 us fixed delay is deliberate: real tens-of-km delay breaks 802.11 ACK timeouts.
    ch->SetPropagationDelayModel(CreateObjectWithAttributes<RandomPropagationDelayModel>(
        "Variable", StringValue("ns3::ConstantRandomVariable[Constant=0.000001]")));
    return ch;
  };
  Ptr<YansWifiChannel> chL = makeChannel(net.lossL);
  Ptr<YansWifiChannel> chKu = makeChannel(net.lossKu);

  YansWifiPhyHelper phyLShip, phyLUav, phyKuShip, phyKuUav;
  SetPhy(phyLShip, chL, mp.L, mp.L.txShipDbm, mp.L.gainShipDbi, mp.noiseFigureDb, mp.phyMinRssiDbm);
  SetPhy(phyLUav, chL, mp.L, mp.L.txUavDbm, mp.L.gainUavDbi, mp.noiseFigureDb, mp.phyMinRssiDbm);
  SetPhy(phyKuShip, chKu, mp.Ku, mp.Ku.txShipDbm, mp.Ku.gainShipDbi, mp.noiseFigureDb, mp.phyMinRssiDbm);
  SetPhy(phyKuUav, chKu, mp.Ku, mp.Ku.txUavDbm, mp.Ku.gainUavDbi, mp.noiseFigureDb, mp.phyMinRssiDbm);

  WifiMacHelper mac;
  mac.SetType("ns3::AdhocWifiMac");  // no AP: every radio is a peer
  // telemetryQos: telemetry packets carry an EF ToS (-> AC_VO). A legacy 802.11a MAC only honours access
  // categories when QoS is switched on, so enable it on the L radios (HT/VHT/HE are always QoS).
  WifiMacHelper macL;
  macL.SetType("ns3::AdhocWifiMac", "QosSupported", BooleanValue(opt.telemetryQos));

  // Installed ships first, then UAVs, so device index == node index on both bands.
  WifiHelper wifiL = MakeWifi(mp.L, opt), wifiKu = MakeWifi(mp.Ku, opt);
  net.devL = wifiL.Install(phyLShip, macL, net.ships);
  net.devL.Add(wifiL.Install(phyLUav, macL, net.uavs));
  net.devKu = wifiKu.Install(phyKuShip, mac, net.ships);
  net.devKu.Add(wifiKu.Install(phyKuUav, mac, net.uavs));
  WifiHelper::AssignStreams(net.devL, 100);
  WifiHelper::AssignStreams(net.devKu, 2000);
  return net;
}

}  // namespace uavmesh
