#include "results.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>

namespace uavmesh {

void WriteStepsCsv(const std::string& path, const Scenario& sc, const ModelParams& mp, const TrafficOptions& to,
                   const std::vector<uint64_t>& stepTx, const std::vector<uint64_t>& stepRx, double simTimeS) {
  const std::filesystem::path fp(path);
  if (fp.has_parent_path()) std::filesystem::create_directories(fp.parent_path());
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << "step,t_start_s,links_L,links_Ku,telemetry_tx_pkts,telemetry_rx_receptions,telemetry_pdr\n";
  const int receivers = sc.nNodes - 1;
  for (int k = 0; k < sc.nSteps; ++k) {
    int nL = 0, nKu = 0;
    for (const Edge& e : sc.edges) {
      if (e.step != k) continue;
      if (!mp.useUav && (sc.isUav(e.i) || sc.isUav(e.j))) continue;
      (e.band == Band::Ku ? nKu : nL)++;
    }
    const double t0 = k * sc.stepS, t1 = (k + 1 < sc.nSteps) ? (k + 1) * sc.stepS : simTimeS;
    const double dur = std::max(0.0, std::min(t1, simTimeS) - std::max(t0, to.warmup));
    const uint64_t possible = static_cast<uint64_t>(
        std::llround(sc.nShips * (dur / to.telemetryPeriodS) * receivers * to.telemetryBurstPkts));
    char buf[200];
    std::snprintf(buf, sizeof buf, "%d,%.0f,%d,%d,%llu,%llu,%.4f\n", k, t0, nL, nKu, (unsigned long long)stepTx[k],
                  (unsigned long long)stepRx[k], possible ? double(stepRx[k]) / double(possible) : 0.0);
    f << buf;
  }
}

std::string IsoUtcNow() {
  const std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&t));
  return buf;
}

std::string GitCommit(const std::string& dir) {
  const std::string cmd = "git -C '" + dir + "' rev-parse HEAD 2>/dev/null";
  std::unique_ptr<FILE, int (*)(FILE*)> p(popen(cmd.c_str(), "r"), pclose);
  char buf[128] = {0};
  if (!p || !std::fgets(buf, sizeof buf, p.get())) return "unknown";
  std::string s(buf);
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r')) s.pop_back();
  return s.size() == 40 ? s : "unknown";
}

namespace {
std::string Esc(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if (c == '\n') o += "\\n";
    else o += c;
  }
  return o;
}
}  // namespace

void WriteMetaJson(const std::string& path, const Scenario& sc, const RunInfo& info) {
  const std::filesystem::path fp(path);
  if (fp.has_parent_path()) std::filesystem::create_directories(fp.parent_path());
  std::ofstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("cannot write " + path);
  f << "{\n  \"command_line\": [";
  for (size_t i = 0; i < info.args.size(); ++i) f << (i ? ", " : "") << "\"" << Esc(info.args[i]) << "\"";
  f << "],\n  \"parameters\": {\n";
  for (size_t i = 0; i < info.parameters.size(); ++i)
    f << "    \"" << Esc(info.parameters[i].first) << "\": \"" << Esc(info.parameters[i].second) << "\""
      << (i + 1 < info.parameters.size() ? "," : "") << "\n";
  f << "  },\n  \"input_sha256\": {\"nodes.csv\": \"" << sc.nodesSha256 << "\", \"links.csv\": \"" << sc.linksSha256 << "\"},\n"
    << "  \"scenario\": {\"nodes\": " << sc.nNodes << ", \"ships\": " << sc.nShips << ", \"uavs\": " << sc.nUav
    << ", \"steps\": " << sc.nSteps << ", \"step_s\": " << sc.stepS << "},\n"
    << "  \"ns3_git_commit\": \"" << info.ns3Commit << "\",\n  \"program_git_commit\": \"" << info.programCommit << "\",\n"
    << "  \"rng_run\": " << info.run << ",\n  \"sim_time_s\": " << info.simTimeS << ",\n  \"start_utc\": \"" << info.startUtc
    << "\",\n  \"wall_clock_s\": " << info.wallClockS << "\n}\n";
}

void PrintSummary(std::ostream& os, const ModelParams& mp, const NetworkOptions& opt, const Collector& col,
                  const MacSummary& mac, uint64_t dataSendFailures, const std::string& out, const Scenario& sc, bool etxFiles,
                  bool phyFile) {
  const FlowRow tel = col.Total(Cls::Telemetry), dat = col.Total(Cls::Data);
  os << "\n===== SUMMARY (" << (mp.useUav ? "with UAV" : "ships only") << ", " << opt.routing << ", sea state "
     << mp.seaState << ") =====\n";
  (void)sc;
  os << "Telemetry PDR (every ship -> every node): " << 100.0 * tel.pdr << " %\n"
     << "Telemetry mean e2e delay            : " << tel.meanDelayMs << " ms\n"
     << "Telemetry mean hop count            : " << tel.meanHops << "\n"
     << "Data-transfer PDR (ship->UAV)       : " << 100.0 * dat.pdr << " %\n"
     << "Data-transfer mean e2e delay        : " << dat.meanDelayMs << " ms\n"
     << "Data-transfer mean hop count        : " << dat.meanHops << "\n"
     << "Data-transfer socket send failures  : " << dataSendFailures
     << (dataSendFailures ? "  <-- packets that never reached the wire at all, see _drops.csv" : "") << "\n"
     << "MAC failed attempts L / Ku         : " << mac.failL << " / " << mac.failKu
     << (mac.traceOk ? "" : "  (trace NOT connected - ignore)") << "\n"
     << "MAC frames dropped after retries    : " << mac.dropL << " / " << mac.dropKu << "\n"
     << "Files  : " << out << "_telemetry.csv, " << out << "_datatransfer.csv, " << out << "_steps.csv, " << out
     << "_linkbudget.csv, " << out << "_mac.csv\n";
  os << "More   : " << out << "_lthroughput.csv, " << out << "_latency.csv, " << out << "_drops.csv, " << out << "_meta.json"
     << (etxFiles ? ", " + out + "_linketx.csv, " + out + "_etx.csv" : "") << (phyFile ? ", " + out + "_phy.csv" : "") << "\n";
  os << "Loss accounting (offered = delivered + causes + unaccounted), telemetry: offered " << tel.offered << ", delivered " << tel.rx
     << ", unaccounted " << tel.unaccounted << "; data: offered " << dat.offered << ", delivered " << dat.rx << ", unaccounted "
     << dat.unaccounted << " -> " << (col.LossAccountingOk() ? "OK (within 0.1%)" : "NOT within 0.1% - see _drops.csv") << "\n";
  os << "In flight at the end: " << mac.queuedAtEnd << " MPDU(s) still queued in the Wi-Fi MAC queues (all frame types, incl. OLSR and relays); they explain part of any 'unaccounted'\n";
  os << "Burst throughput: Ku sum of per-ship mean " << dat.throughputKbps / 1000.0 << " Mbps (see throughput_kbps / min_burst_kbps)\n";
}

void PrintCapacityCheck(std::ostream& os, const ModelParams& mp, const TrafficOptions& to, bool rtscts, const CapacityInput& in) {
  auto rateOf = [&](const BandParams& bp, const BandPlan* plan) {
    if (in.adaptive && plan && !plan->links.empty()) {  // mean of the per-link best rates
      double sum = 0;
      int n = 0;
      for (const LinkPlan& l : plan->links) if (l.rateMbps > 0) { sum += l.rateMbps; ++n; }
      return n ? sum / n : 0.0;
    }
    for (const ModeEntry& e : modeTable(bp.standard, static_cast<int>(bp.widthMHz)))
      if (e.mode == bp.mode) return e.rateMbps;
    return 0.0;
  };
  char buf[320];
  struct Row { const BandParams* bp; const BandPlan* plan; int pkt; int overlap; double pace; double mult; const char* what; };
  const Row rows[2] = {{&mp.Ku, in.ku, to.dataPktSize, in.kuOverlap, in.kuPaceMbps, 1.0, "Ku data"},
                       {&mp.L, in.l, to.telemetryBytes, in.lOverlap, in.lPaceMbps, in.meanHopsL, "L telemetry"}};
  for (const Row& r : rows) {
    const double rate = rateOf(*r.bp, r.plan);
    const double cap = rate > 0 ? r.pkt * 8.0 / frameAirtimeUs(r.bp->standard, rate, r.pkt, rtscts) : 0.0;
    const double offered = r.overlap * r.pace * r.mult;
    std::snprintf(buf, sizeof buf,
                  "[capacity] %-11s channel (%s %d MHz, %s%.1f Mbps PHY): est. MAC capacity %.1f Mbps (no aggregation) vs offered %.1f Mbps "
                  "(%d ship(s) overlapping x %.2f Mbps%s)%s",
                  r.what, r.bp->standard.c_str(), static_cast<int>(r.bp->widthMHz), in.adaptive ? "mean link " : "", rate, cap, offered,
                  r.overlap, r.pace, r.mult > 1.0 ? " x mean hops" : "", offered > cap ? "   *** OFFERED LOAD EXCEEDS ESTIMATED CAPACITY ***" : "");
    os << buf << "\n";
  }
}

}  // namespace uavmesh
