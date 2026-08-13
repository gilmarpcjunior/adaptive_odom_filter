#include <adaptive_odom_filter/ekf_adaptive_tools.h>

#include <fstream>
#include <iomanip>
#include <unistd.h>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>

using namespace adaptive_odom_filter;
namespace {
CanonicalEvent roundtrip_event(const CanonicalEvent &event, bool enabled) {
  if (!enabled) return event;
  CanonicalEvent decoded;
  if (!deserialize_canonical_event(serialize_canonical_event(event), decoded)) throw std::runtime_error("canonical event round-trip failed");
  if (serialize_canonical_event(event) != serialize_canonical_event(decoded)) throw std::runtime_error("canonical event identity changed during round-trip");
  return decoded;
}
std::string read_file(const std::string &path) {
  std::ifstream input(path);
  return std::string((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
}
std::string run_trace(bool round_trip, int tag) {
  AdaptiveOdomFilter filter; filter.enableLidar = true; filter.enableWheel = true; filter.measurementReorderWindowSec = 0.0;
  CanonicalEvent pose; pose.source = SourceKind::lidar; pose.timestamp_ns = 1'000'000'000LL; pose.source_sequence = 0; pose.producer_id = "golden";
  pose.measurement = Eigen::VectorXd::Zero(6); pose.covariance = Eigen::MatrixXd::Identity(6,6)*1e-3; pose.covariance_status = CovarianceStatus::valid; pose.covariance_reason = "valid";
  const std::string diag_path = "/tmp/adaptive_odom_filter_standalone_" + std::to_string(static_cast<long long>(getpid())) + "_" + std::to_string(tag) + ".jsonl";
  filter.configure_diagnostics(true, diag_path, "standalone-parity");
  std::ostringstream out; out << std::setprecision(17);
  auto append = [&](const AdaptiveOdomFilter::CanonicalResult &result) {
    const auto &s = result.snapshot; out << s.event_sequence << "|" << result.state_result_emitted << "|" << s.timestamp_ns << "|" << static_cast<int>(s.source) << "|" << s.adapter_sequence << "|" << s.producer_id << "|" << static_cast<int>(s.decision) << "|" << s.reason << "|" << s.classification << "|" << static_cast<int>(s.lifecycle) << "|" << s.state_valid << "|";
    for (int i=0;i<5;++i) out << s.native_state(i) << ','; out << '|';
    for (int i=0;i<5;++i) for (int j=0;j<5;++j) out << s.native_covariance(i,j) << ','; out << '\n';
  };
  append(filter.process(roundtrip_event(pose, round_trip)));
  pose.timestamp_ns = 1'100'000'000LL; pose.source_sequence = 1; pose.measurement(0) = .2; pose.measurement(5) = .03; append(filter.process(roundtrip_event(pose, round_trip)));
  CanonicalEvent wheel; wheel.source = SourceKind::wheel; wheel.timestamp_ns = 1'150'000'000LL; wheel.source_sequence = 0; wheel.producer_id = "golden"; wheel.measurement = Eigen::VectorXd::Zero(3); wheel.measurement(0)=.4; wheel.measurement(2)=.1; wheel.covariance=Eigen::MatrixXd::Identity(3,3)*.1; wheel.covariance_reason="valid"; append(filter.process(roundtrip_event(wheel, round_trip)));
  filter.finalize_stream("standalone_parity");
  out << "diagnostics=" << read_file(diag_path) << "\n";
  const auto c = filter.counters();
  out << "counters=" << c.adapter_received << "," << c.adapter_rejected << "," << c.adapter_accepted << "," << c.enqueued << "," << c.terminally_rejected << "," << c.processed << "," << c.update_attempted << "," << c.update_accepted << "," << c.update_rejected << "," << c.state_result_emitted << "," << c.result_drained << "," << c.publish_succeeded << "," << c.publish_failed << "," << c.snapshots_produced << "," << c.snapshots_published << "," << c.merger_late_rejected << "," << c.merger_pressure_rejected << "," << c.no_op_bypassed << "\n";
  return out.str();
}
}
int main() {
  try { const auto first=run_trace(false, 1), second=run_trace(true, 2); if (first != second) throw std::runtime_error("canonical replay is not deterministic"); std::cout << "standalone_replay_sha256=" << sha256_hex(first) << '\n'; return 0; }
  catch (const std::exception &error) { std::cerr << "standalone_replay_failed: " << error.what() << '\n'; return 1; }
}
