#include <adaptive_odom_filter/ekf_adaptive_tools.h>

#include <Eigen/Eigenvalues>

#include <fstream>
#include <iostream>
#include <unistd.h>
#include <stdexcept>

using namespace adaptive_odom_filter;
namespace {
void require(bool condition, const char *message) { if (!condition) throw std::runtime_error(message); }
CanonicalEvent lidar(StampNs stamp, double x, double yaw, CovarianceStatus status = CovarianceStatus::valid, std::string reason = "valid") {
  CanonicalEvent event; event.source = SourceKind::lidar; event.timestamp_ns = stamp; event.source_sequence = 0; event.producer_id = "synthetic_lidar";
  event.measurement = Eigen::VectorXd::Zero(6); event.measurement(0) = x; event.measurement(5) = yaw;
  event.covariance = Eigen::MatrixXd::Identity(6, 6) * 1e-3; event.covariance_status = status; event.covariance_reason = std::move(reason); return event;
}
CanonicalEvent wheel(StampNs stamp, double v, double wz) {
  CanonicalEvent event; event.source = SourceKind::wheel; event.timestamp_ns = stamp; event.source_sequence = 0; event.producer_id = "synthetic_wheel";
  event.measurement = Eigen::VectorXd::Zero(3); event.measurement(0) = v; event.measurement(2) = wz; event.covariance = Eigen::MatrixXd::Identity(3, 3) * .1; event.covariance_reason = "valid"; return event;
}
}
int main() {
  try {
    const StampNs t0 = 1'786'403'242'586'165'000LL;
    AdaptiveOdomFilter wheel_first; wheel_first.enableLidar = true; wheel_first.enableWheel = true;
    auto wheel_result = wheel_first.process(wheel(t0, 2.0, .5));
    require(!wheel_result.snapshot.state_valid && wheel_result.snapshot.reason == "wheel_before_lidar_initialization", "wheel-first created valid state");
    auto invalid_first = wheel_first.process(lidar(t0 + 1, 0.0, 0.0, CovarianceStatus::invalid, "zero_covariance"));
    require(!invalid_first.snapshot.state_valid, "invalid first lidar initialized state");
    auto init = wheel_first.process(lidar(t0 + 2, 1.0, 0.1));
    require(init.snapshot.state_valid && init.snapshot.decision == UpdateDecision::initialized, "valid lidar did not initialize");
    require(init.snapshot.native_state(0) == 1.0, "initial pose mismatch");

    const std::string vx_diag = "/tmp/adaptive_odom_filter_vx_only_regression_" + std::to_string(static_cast<long long>(getpid())) + ".jsonl";
    const std::string vx_effective = "wheel_use_vx=true\nwheel_use_wz=false\n";
    AdaptiveOdomFilter vx_only; vx_only.enableLidar = true; vx_only.enableWheel = true;
    vx_only.wheelUseVx = true; vx_only.wheelUseWz = false;
    vx_only.configure_diagnostics(true, vx_diag, sha256_hex(vx_effective), vx_effective);
    vx_only.process(lidar(t0, 0.0, 0.0));
    const auto vx_wheel = vx_only.process(wheel(t0 + 100000000, 0.5, 0.9));
    vx_only.finalize_stream("vx_only_regression");
    std::ifstream vx_trace(vx_diag); std::string vx_line; bool vx_config_seen = false; bool vx_row_seen = false;
    while (std::getline(vx_trace, vx_line)) {
      if (vx_line.find("776865656c5f7573655f76783d747275650a776865656c5f7573655f777a3d66616c73650a") != std::string::npos) vx_config_seen = true;
      if (vx_line.find("\"record_type\":\"ekf_update\"") != std::string::npos &&
          vx_line.find("\"source\":\"wheel\"") != std::string::npos &&
          vx_line.find("\"measurement_dim\":1") != std::string::npos &&
          vx_line.find("\"H\":[[0,0,0,1,0]]") != std::string::npos) vx_row_seen = true;
    }
    require(vx_wheel.snapshot.state_valid, "vx-only wheel update did not preserve valid state");
    require(vx_config_seen, "vx-only effective configuration did not expose wheel_use_wz=false");
    require(vx_row_seen, "vx-only wheel update did not use only the vx row");

    AdaptiveOdomFilter anchor; anchor.enableLidar = true; anchor.sourceAnchoredMode = true;
    auto anchor_invalid = anchor.process(lidar(t0, .7, -3.13, CovarianceStatus::invalid, "zero_covariance"));
    require(anchor_invalid.snapshot.state_valid, "pose-valid invalid covariance was not source-anchor usable");
    require(anchor_invalid.snapshot.native_state(0) == .7 && anchor_invalid.snapshot.native_state(2) < -3.0, "source anchor changed pose");

    AdaptiveOdomFilter no_wheel; no_wheel.enableLidar = true; no_wheel.enableWheel = false;
    AdaptiveOdomFilter infinite; infinite.enableLidar = true; infinite.enableWheel = true; infinite.wheelInfiniteR = true;
    const auto no_init = no_wheel.process(lidar(t0, 0.0, 0.0));
    const auto inf_init = infinite.process(lidar(t0, 0.0, 0.0));
    const auto no_lidar = no_wheel.process(lidar(t0 + 100'000'000, 0.1, 0.02));
    const auto inf_before = infinite.process(lidar(t0 + 100'000'000, 0.1, 0.02));
    const auto no_after = no_wheel.process(lidar(t0 + 200'000'000, 0.2, 0.04));
    infinite.process(wheel(t0 + 150'000'000, .3, .1));
    const auto inf_after = infinite.process(lidar(t0 + 200'000'000, 0.2, 0.04));
    require(no_init.snapshot.native_state.isApprox(inf_init.snapshot.native_state, 0.0), "infinite-R initialization mismatch");
    require(no_lidar.snapshot.native_state.isApprox(inf_before.snapshot.native_state, 0.0) &&
            no_lidar.snapshot.native_covariance.isApprox(inf_before.snapshot.native_covariance, 0.0),
            "infinite-R changed state before comparable result");
    require(no_after.snapshot.native_state.isApprox(inf_after.snapshot.native_state, 0.0) &&
            no_after.snapshot.native_covariance.isApprox(inf_after.snapshot.native_covariance, 0.0),
            "infinite-R is not exactly no-wheel at comparable LiDAR result");
    require(inf_after.snapshot.timestamp_ns == no_after.snapshot.timestamp_ns, "infinite-R changed result timestamp");
    require(infinite.counters().no_op_bypassed == 1, "infinite-R bypass was not auditable");

    EventTimeMerger merger;
    merger.configure({SourceKind::lidar, SourceKind::wheel}, 0, 16);
    auto l0 = lidar(t0, 0.0, 0.0); l0.event_sequence = 0; l0.source_sequence = 0;
    auto w0 = wheel(t0, 1.0, 0.1); w0.event_sequence = 1; w0.source_sequence = 0;
    auto l1 = lidar(t0 + 1, 1.0, 0.1); l1.event_sequence = 2; l1.source_sequence = 1;
    auto w1 = wheel(t0 + 1, 1.0, 0.1); w1.event_sequence = 3; w1.source_sequence = 1;
    auto l2 = lidar(t0 + 2, 2.0, 0.2); l2.event_sequence = 4; l2.source_sequence = 2;
    auto w2 = wheel(t0 + 2, 1.0, 0.1); w2.event_sequence = 5; w2.source_sequence = 2;
    for (const auto &event : {l2, w0, l0, w2, l1, w1}) {
      std::string reason; require(merger.submit(event, reason), "valid callback permutation rejected");
    }
    const auto merged = merger.finish_all();
    require(merged.size() == 6, "merger tail lost valid events");
    for (std::size_t i = 1; i < merged.size(); ++i) {
      require(merged[i-1].timestamp_ns <= merged[i].timestamp_ns, "merger output is not event-time sorted");
    }
    require(merged[0].source == SourceKind::wheel && merged[1].source == SourceKind::lidar,
            "equal timestamp ordering is not canonical");

    EventTimeMerger inactive;
    inactive.configure({SourceKind::lidar, SourceKind::wheel}, 0, 16);
    std::string reason;
    require(inactive.submit(lidar(t0, 0.0, 0.0), reason), "inactive fixture submit failed");
    inactive.finish_channel(SourceKind::wheel);
    require(inactive.release_ready().size() == 1, "finished channel incorrectly blocked release");

    EventTimeMerger pressure;
    pressure.configure({SourceKind::lidar}, 0, 2);
    require(pressure.submit(lidar(t0, 0, 0), reason), "pressure fixture first submit failed");
    require(pressure.submit(lidar(t0 + 1, 1, .1), reason), "pressure fixture second submit failed");
    require(!pressure.submit(lidar(t0 + 2, 2, .2), reason) && reason == "merger_queue_pressure",
            "queue pressure was not fail-closed");
    pressure.finish_all();

    AdaptiveOdomFilter ordering; ordering.enableLidar = true; ordering.measurementReorderWindowSec = .5; ordering.start();
    ordering.correction_lidar_data(lidar(t0 + 2, 2.0, .2).measurement, Eigen::MatrixXd::Identity(6,6)*1e-3, 0, 0, 0, false, t0+2, CovarianceStatus::valid, "valid", 0, "producer");
    ordering.correction_lidar_data(lidar(t0, 0.0, 0).measurement, Eigen::MatrixXd::Identity(6,6)*1e-3, 0, 0, 0, false, t0, CovarianceStatus::valid, "valid", 0, "producer");
    ordering.correction_lidar_data(lidar(t0+1, 1.0, .1).measurement, Eigen::MatrixXd::Identity(6,6)*1e-3, 0, 0, 0, false, t0+1, CovarianceStatus::valid, "valid", 1, "producer");
    ordering.stop();
    std::vector<StampNs> stamps; AdaptiveOdomFilter::StateSnapshot snapshot;
    while (ordering.pop_state_snapshot(snapshot)) stamps.push_back(snapshot.timestamp_ns);
    require(stamps.size() == 3 && stamps[0] == t0 && stamps[1] == t0+1 && stamps[2] == t0+2, "flush order differs from live order");
    const auto first_finish = ordering.finish_stream(); const auto second_finish = ordering.finish_stream();
    require(first_finish.complete && second_finish.complete, "finish is not idempotent");

    std::cout << "v2_behavior_ok\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "v2_behavior_failed: " << error.what() << '\n'; return 1;
  }
}
