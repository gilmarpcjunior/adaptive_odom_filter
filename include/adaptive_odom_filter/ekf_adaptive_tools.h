#pragma once

#include <adaptive_odom_filter/timestamped_measurements.h>
#include <Eigen/Dense>

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace adaptive_odom_filter {

enum class StateIndex : int { px = 0, py = 1, yaw = 2, v = 3, wz = 4 };
using NativeState = Eigen::Matrix<double, 5, 1>;
using NativeCovariance = Eigen::Matrix<double, 5, 5>;

enum class SourceKind : std::uint8_t { imu = 0, wheel = 1, visual = 2, lidar = 3 };
enum class CovarianceStatus : std::uint8_t { missing = 0, valid = 1, invalid = 2 };
enum class LifecycleState : std::uint8_t { uninitialized = 0, initialized = 1, running = 2, finished = 3, failed = 4 };
enum class ExecutionState : std::uint8_t { constructed = 0, accepting = 1, finishing = 2, finished = 3, failed = 4 };
enum class UpdateDecision : std::uint8_t {
  initialized = 0, processed = 1, robust = 2, source_anchored = 3, recovered = 4,
  prediction_only = 5, rejected = 6, invalid = 7, failed = 8
};

const char *source_name(SourceKind);
const char *decision_name(UpdateDecision);
const char *lifecycle_name(LifecycleState);
const char *execution_name(ExecutionState);
std::string sha256_hex(std::string_view bytes);

struct CanonicalEvent {
  SourceKind source{SourceKind::imu};
  StampNs timestamp_ns{0};
  std::optional<std::uint64_t> source_sequence;
  std::optional<std::uint64_t> event_sequence;
  std::uint64_t adapter_sequence{0};
  std::string producer_id{"canonical"};
  Eigen::VectorXd measurement;
  Eigen::MatrixXd covariance;
  double source_dt{0.0};
  double corner{0.0};
  double surf{0.0};
  double average_intensity{0.0};
  double omegaz_imu{std::numeric_limits<double>::quiet_NaN()};
  bool covariance_is_twist{false};
  CovarianceStatus covariance_status{CovarianceStatus::valid};
  std::string covariance_reason{"not_checked"};
  std::optional<RawStampFields> original_stamp;
};

struct EventMergerStats {
  std::uint64_t submitted{0};
  std::uint64_t released{0};
  std::uint64_t rejected_late{0};
  std::uint64_t rejected_finished{0};
  std::uint64_t rejected_pressure{0};
};

class EventTimeMerger {
public:
  EventTimeMerger() = default;
  void configure(const std::vector<SourceKind> &required_channels, StampNs bounded_lateness_ns, std::size_t max_queue_size = 8192);
  bool submit(CanonicalEvent event, std::string &reason);
  std::vector<CanonicalEvent> release_ready();
  void finish_channel(SourceKind source);
  std::vector<CanonicalEvent> finish_all();
  EventMergerStats stats() const { return stats_; }
  bool empty() const { return pending_.empty(); }
  std::string policy_description() const;
private:
  static bool event_less(const CanonicalEvent &, const CanonicalEvent &);
  bool required(SourceKind) const;
  bool ready_for(const CanonicalEvent &) const;
  std::vector<SourceKind> required_channels_;
  std::array<StampNs, 4> watermark_ns_{};
  std::array<bool, 4> have_watermark_{};
  std::array<bool, 4> finished_{};
  std::vector<CanonicalEvent> pending_;
  StampNs last_released_stamp_ns_{0};
  bool have_released_stamp_{false};
  StampNs bounded_lateness_ns_{0};
  std::size_t max_queue_size_{8192};
  EventMergerStats stats_;
};

std::string serialize_canonical_event(const CanonicalEvent &event);
bool deserialize_canonical_event(std::string_view encoded, CanonicalEvent &event);

struct UpdateResult {
  UpdateDecision decision{UpdateDecision::failed};
  std::string reason{"not_attempted"};
  std::string source_validity_reason;
  std::string regularization_action{"none"};
  std::string recovery_action{"none"};
  bool success{false};
  bool state_valid{false};
  double nis{std::numeric_limits<double>::quiet_NaN()};
  double threshold{std::numeric_limits<double>::quiet_NaN()};
  double robust_weight{1.0};
  double condition_number{std::numeric_limits<double>::quiet_NaN()};
  double minimum_eigenvalue{std::numeric_limits<double>::quiet_NaN()};
  NativeState posterior{NativeState::Zero()};
  NativeCovariance posterior_covariance{NativeCovariance::Zero()};
  Eigen::VectorXd innovation;
  Eigen::VectorXd correction;
  Eigen::MatrixXd R;
  Eigen::MatrixXd S_raw;
  Eigen::MatrixXd S;
  Eigen::MatrixXd K;
};

struct FastLioCovarianceResult {
  CovarianceStatus status{CovarianceStatus::invalid};
  Eigen::Matrix3d planar{Eigen::Matrix3d::Zero()};
  Eigen::Matrix3d planar_raw{Eigen::Matrix3d::Zero()};
  Eigen::Matrix<double, 3, 6> conversion_jacobian{Eigen::Matrix<double, 3, 6>::Zero()};
  double raw_minimum_eigenvalue{std::numeric_limits<double>::quiet_NaN()};
  double converted_minimum_eigenvalue{std::numeric_limits<double>::quiet_NaN()};
  double symmetry_error{std::numeric_limits<double>::quiet_NaN()};
  std::string reason_code{"not_checked"};
  std::string reason{"not_checked"};
};

struct FilterCounters {
  // Canonical accounting names.
  std::uint64_t adapter_received{0};
  std::uint64_t adapter_rejected{0};
  std::uint64_t adapter_accepted{0};
  std::uint64_t enqueued{0};
  std::uint64_t terminally_rejected{0};
  std::uint64_t processed{0};
  std::uint64_t update_attempted{0};
  std::uint64_t update_accepted{0};
  std::uint64_t update_rejected{0};
  std::uint64_t state_result_emitted{0};
  std::uint64_t result_drained{0};
  std::uint64_t publish_succeeded{0};
  std::uint64_t publish_failed{0};

  // Stable compatibility and diagnostic counters retained for prior artifacts.
  std::uint64_t received{0};
  std::uint64_t validated{0};
  std::uint64_t invalid{0};
  std::uint64_t rejected{0};
  std::uint64_t initialized{0};
  std::uint64_t anchored{0};
  std::uint64_t recovered{0};
  std::uint64_t quarantined{0};
  std::uint64_t failed{0};
  std::uint64_t snapshots_produced{0};
  std::uint64_t snapshots_published{0};
  std::uint64_t duplicate_rejected{0};
  std::uint64_t stale_rejected{0};
  std::uint64_t writer_backlog{0};
  std::uint64_t writer_overflow{0};
  std::uint64_t merger_late_rejected{0};
  std::uint64_t merger_pressure_rejected{0};
  std::uint64_t no_op_bypassed{0};
};

struct FinishSummary {
  bool complete{false};
  std::string close_reason{"not_finished"};
  FilterCounters counters;
};

class AdaptiveOdomFilter {
public:
  static constexpr int kNativeStateDim = 5;
  static constexpr int kProjectedStateDim = 12;

  struct StateSnapshot {
    Eigen::VectorXd state;
    Eigen::MatrixXd covariance;
    NativeState native_state{NativeState::Zero()};
    NativeCovariance native_covariance{NativeCovariance::Zero()};
    StampNs timestamp_ns{0};
    double timestamp{0.0};
    std::uint64_t sequence{0};
    std::uint64_t event_sequence{0};
    std::uint64_t result_sequence{0};
    std::uint64_t adapter_sequence{0};
    std::optional<std::uint64_t> source_sequence;
    std::string producer_id{"canonical"};
    SourceKind source{SourceKind::imu};
    char update_model{'\0'};
    UpdateDecision decision{UpdateDecision::failed};
    std::string reason{"not_available"};
    std::string classification{"unknown"};
    LifecycleState lifecycle{LifecycleState::uninitialized};
    bool state_valid{false};
  };

  struct CanonicalResult {
    StateSnapshot snapshot;
    std::uint64_t event_sequence{0};
    bool state_result_emitted{false};
  };

  static NativeState ctrv_transition(const NativeState &, double dt);
  static NativeCovariance ctrv_jacobian(const NativeState &, double dt);
  static NativeCovariance process_noise_covariance(const NativeState &, double dt, double qa, double qw);
  static FastLioCovarianceResult convert_fastlio_covariance(
    const Eigen::Matrix<double, 6, 6> &, const Eigen::Vector3d &rpy);
  static UpdateResult validated_linear_update(
    const NativeState &, const NativeCovariance &, const Eigen::VectorXd &, const Eigen::VectorXd &,
    const Eigen::MatrixXd &, const Eigen::MatrixXd &, SourceKind, double threshold, bool gate,
    double covariance_floor = 0.0);

private:
  struct PendingMeasurement : CanonicalEvent {
    std::uint64_t assigned_event_sequence{0};
  };

  NativeState x_{NativeState::Zero()};
  NativeCovariance P_{NativeCovariance::Identity() * 0.1};
  NativeState published_x_{NativeState::Zero()};
  NativeCovariance published_P_{NativeCovariance::Identity() * 0.1};

  std::atomic_bool accepting_{true};
  std::atomic_bool running_{false};
  std::atomic_bool finish_requested_{false};
  std::atomic_bool terminal_written_{false};
  std::atomic<LifecycleState> lifecycle_{LifecycleState::uninitialized};
  std::atomic<ExecutionState> execution_{ExecutionState::constructed};
  std::atomic<StampNs> last_update_stamp_ns_{0};

  bool have_event_stamp_{false};
  bool merger_configured_{false};
  std::atomic_bool have_lidar_pose_{false};
  StampNs last_event_stamp_ns_{0};
  std::array<StampNs, 4> last_source_stamp_ns_{};
  std::array<bool, 4> have_source_stamp_{};
  std::uint64_t next_event_sequence_{0};
  std::uint64_t next_adapter_sequence_{0};
  std::uint64_t next_result_sequence_{0};
  std::uint64_t next_snapshot_sequence_{0};
  std::uint64_t last_result_sequence_{0};
  std::uint64_t primary_conflict_streak_{0};
  bool wheel_quarantined_{false};
  UpdateDecision last_decision_{UpdateDecision::failed};
  std::string last_reason_{"not_available"};
  std::string last_classification_{"unknown"};

  std::vector<PendingMeasurement> pending_measurements_;
  EventTimeMerger event_merger_;
  CausalImuGyroHistory imu_gyro_history_;
  std::deque<StateSnapshot> ready_snapshots_;

  mutable std::mutex ingress_mutex_;
  mutable std::mutex finish_mutex_;
  mutable std::mutex state_mutex_;
  mutable std::mutex counter_mutex_;
  mutable std::mutex diagnostic_mutex_;
  std::condition_variable ingress_cv_;
  std::thread worker_;
  FilterCounters counters_;

  bool diagnostics_enabled_{false};
  std::ofstream diagnostic_stream_;
  std::string diagnostics_path_;
  std::string diagnostics_configuration_hash_;

  static bool pending_less(const PendingMeasurement &, const PendingMeasurement &);
  static bool valid_native_covariance(const NativeCovariance &, double floor = 0.0);
  static NativeState projected_to_native(const Eigen::VectorXd &);
  static NativeCovariance projected_covariance_to_native(const Eigen::MatrixXd &);
  static Eigen::VectorXd expand_state(const NativeState &);
  static Eigen::MatrixXd expand_covariance(const NativeCovariance &);
  static std::string source_classification(UpdateDecision);

  void increment_counter(std::uint64_t FilterCounters::*member, std::uint64_t amount = 1);
  void enqueue_measurement(PendingMeasurement);
  void configure_event_merger_locked();
  void move_released_measurements_locked();
  StateSnapshot process_measurement(const PendingMeasurement &, bool count_ingress);
  bool prediction_stage(double dt, std::string &reason);
  void initialize_from_lidar(
    const PendingMeasurement &, const Eigen::Vector3d &, const Eigen::Matrix3d &, bool covariance_usable,
    double event_dt, double source_dt);
  bool direct_pose_update(const PendingMeasurement &, double event_dt, double source_dt);
  bool wheel_update(const PendingMeasurement &, double event_dt, double source_dt);
  bool attitude_update(const PendingMeasurement &, double event_dt, double source_dt);
  StateSnapshot publish_posterior(const PendingMeasurement &, char model);
  void run();
  void emit_diagnostic(const std::string &record);
  void write_diagnostic_event(const PendingMeasurement &, const char *decision, double event_dt, double source_dt, const char *record_type = "indicator_result");
  void write_canonical_input_event(const PendingMeasurement &, const char *record_type = "canonical_input_event");
  void write_diagnostic_update(
    const PendingMeasurement &, const UpdateResult &, const Eigen::VectorXd &, const Eigen::MatrixXd &,
    const Eigen::VectorXd &, const Eigen::VectorXd &, const Eigen::MatrixXd &, double event_dt, double source_dt,
    const char *record_type = "ekf_update");
  void write_terminal_record(const std::string &reason);

public:
  // Canonical v2 parameters. The ROS adapter is responsible for strict schema validation.
  bool enableImu{false};
  bool enableImuAttitudeUpdate{false};
  bool enableImuGyroIndicator{false};
  bool enableWheel{false};
  bool enableLidar{false};
  bool enableVisual{false};
  bool wheelUseVx{true};
  bool wheelUseWz{true};
  bool sourceAnchoredMode{false};
  bool sourceAnchoredOnConflict{true};
  bool wheelInfiniteR{false};
  double gyroMaxAgeSec{0.010};
  double measurementReorderWindowSec{0.050};
  std::size_t mergerQueueSize{8192};
  double processAccelNoiseDensity{0.01};
  double processAngularAccelNoiseDensity{0.01};
  double lidarPoseScale{1.0};
  double lidarInnovationGate{16.266236};
  double wheelInnovationGate{13.815511};
  double lidarCovarianceFloor{1.0e-9};
  double wheelCovarianceFloor{0.0};
  // Multipliers apply to wheel measurement covariance only; one is neutral.
  double wheelVxCovarianceInflation{1.0};
  double wheelWzCovarianceInflation{1.0};
  double lidarMissingCovariance{0.25};
  double sourceAnchorInvalidCovariance{1.0};
  double primaryRobustMaxInflation{1.0e6};
  double initialVelocityVariance{1.0};
  double initialYawRateVariance{1.0};
  double wheelVxScale{1.0};
  double gamma_vx{0.0};
  double gamma_omegaz{0.0};
  double adaptiveDisagreementThreshold{0.0};
  double adaptiveMaxVariance{1.0e6};
  std::uint64_t primaryRecoveryRejectStreak{3};

  AdaptiveOdomFilter();
  ~AdaptiveOdomFilter();

  CanonicalResult process(const CanonicalEvent &event);
  void correction_imu_data(
    Eigen::VectorXd, Eigen::MatrixXd, double, StampNs, std::optional<std::uint64_t> = std::nullopt,
    const std::string &producer_id = "ros_adapter");
  void correction_wheel_data(
    Eigen::VectorXd, Eigen::MatrixXd, double, double, StampNs, std::optional<std::uint64_t> = std::nullopt,
    const std::string &covariance_reason = "valid", const std::string &producer_id = "ros_adapter");
  void correction_lidar_data(
    Eigen::VectorXd, Eigen::MatrixXd, double, double, double, bool, StampNs,
    CovarianceStatus = CovarianceStatus::valid, const std::string & = "valid",
    std::optional<std::uint64_t> = std::nullopt, const std::string &producer_id = "ros_adapter");
  void correction_visual_data(
    Eigen::VectorXd, Eigen::MatrixXd, double, StampNs, std::optional<std::uint64_t> = std::nullopt,
    const std::string &producer_id = "ros_adapter");
  void record_adapter_rejection(
    SourceKind, std::optional<StampNs>, const std::string &, std::optional<std::uint64_t> = std::nullopt,
    const std::string &producer_id = "ros_adapter", std::optional<RawStampFields> = std::nullopt);
  void mark_publish_result(bool success);
  void finish_channel(SourceKind);

  void get_state(Eigen::VectorXd &, Eigen::MatrixXd &);
  std::uint64_t get_state(Eigen::VectorXd &, Eigen::MatrixXd &, char &);
  void get_state_snapshot(StateSnapshot &);
  bool pop_state_snapshot(StateSnapshot &);
  StampNs get_last_update_stamp_ns() const;
  double get_last_update_stamp() const;
  void set_initial_state(Eigen::VectorXd, Eigen::MatrixXd);
  void configure_diagnostics(bool, const std::string &, const std::string & = std::string{}, const std::string & = std::string{});
  FinishSummary finish_stream();
  FinishSummary finalize_stream(const std::string & = std::string{"normal"});
  void flush_pending_measurements();
  void start();
  void stop();
  LifecycleState lifecycle() const;
  ExecutionState execution_state() const;
  bool state_valid() const;
  FilterCounters counters() const;
};

}  // namespace adaptive_odom_filter

using AdaptiveOdomFilter = adaptive_odom_filter::AdaptiveOdomFilter;
