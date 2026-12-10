// ns-3 traffic: header-carrying UDP senders/sinks for the two traffic types, executing the plan in traffic_plan.h
// and reporting every send/receive to the Collector. No OnOff apps, no FlowMonitor.
#pragma once
#include <vector>

#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/network-module.h"
#include "measurement.h"
#include "network_builder.h"
#include "params.h"
#include "routing_setup.h"
#include "scenario.h"
#include "traffic_plan.h"

namespace uavmesh {

constexpr uint16_t kTelemetryPort = 9001;  // every node listens (L-band addresses)
constexpr uint16_t kDataPort = 9002;       // every UAV listens (Ku-band addresses)

// 24 bytes at the start of every application payload; counts toward the configured packet size.
class AppHeader : public ns3::Header {
 public:
  static ns3::TypeId GetTypeId();
  ns3::TypeId GetInstanceTypeId() const override { return GetTypeId(); }
  uint32_t GetSerializedSize() const override { return kAppHeaderBytes; }
  void Serialize(ns3::Buffer::Iterator i) const override;
  uint32_t Deserialize(ns3::Buffer::Iterator i) override;
  void Print(std::ostream& os) const override;
  uint8_t cls = 0;  // Cls
  uint16_t src = 0, dst = 0;
  uint32_t burst = 0, seq = 0;
  int64_t tSendNs = 0;
  bool valid = false;  // magic matched
};

struct FlowId {
  Cls cls;
  int src, dst, burst;
  uint32_t seq;
};
// Reads the flow identity from a packet that still has (optionally) LLC/SNAP and IPv4 headers in front of
// UDP + AppHeader. Returns false for anything that is not one of our flows (OLSR, ARP, ...).
bool ExtractFlow(ns3::Ptr<const ns3::Packet> p, bool hasLlc, bool hasIp, FlowId* out);

class TrafficManager {
 public:
  TrafficManager(const Scenario& sc, const NetworkOptions& opt, const TrafficOptions& to, RadioNetwork& net,
                 const AddressBook& book, Collector& col, double simTimeS);
  void Install();
  const std::vector<uint64_t>& StepTelemetryTx() const { return m_stepTx; }
  const std::vector<uint64_t>& StepTelemetryRx() const { return m_stepRx; }
  uint64_t DataSendFailures() const { return m_dataSendFail; }
  const std::vector<DataBurst>& Bursts() const { return m_bursts; }
  const std::vector<TelemetryRound>& Rounds() const { return m_rounds; }

 private:
  void SendData(size_t burstIdx, uint64_t k);
  void SendTelemetry(size_t roundIdx, uint64_t i);
  void Transmit(Cls cls, int src, int dst, int burst, uint32_t seq, int size);
  static void OnRecv(TrafficManager* self, int node, Cls cls, ns3::Ptr<ns3::Socket> s);
  size_t StepOf(double tS) const;

  const Scenario& m_sc;
  NetworkOptions m_opt;
  TrafficOptions m_to;
  RadioNetwork& m_net;
  const AddressBook& m_book;
  Collector& m_col;
  double m_simTime;
  int m_defaultTtl = 64;
  std::vector<DataBurst> m_bursts;
  std::vector<TelemetryRound> m_rounds;
  std::vector<std::vector<TelemetrySend>> m_order;  // per ship
  std::vector<ns3::Ptr<ns3::Socket>> m_dataSock, m_telSock, m_sinks;
  std::vector<uint64_t> m_stepTx, m_stepRx;
  uint64_t m_dataSendFail = 0;
};

}  // namespace uavmesh
