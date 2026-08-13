#include <adaptive_odom_filter/ekf_adaptive_tools.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>

using adaptive_odom_filter::AdaptiveOdomFilter;
using adaptive_odom_filter::CovarianceStatus;
using adaptive_odom_filter::SourceKind;
using adaptive_odom_filter::StampNs;
using adaptive_odom_filter::RawStampFields;

namespace {

bool stamp_from_ros(const builtin_interfaces::msg::Time &stamp, StampNs &result, std::string &reason)
{
  if (stamp.nanosec >= 1'000'000'000U) {
    reason = "timestamp_nanosec_out_of_range";
    return false;
  }
  const long double value = static_cast<long double>(stamp.sec) * 1.0e9L + stamp.nanosec;
  if (value < static_cast<long double>(std::numeric_limits<StampNs>::min()) ||
      value > static_cast<long double>(std::numeric_limits<StampNs>::max())) {
    reason = "timestamp_overflow";
    return false;
  }
  result = static_cast<StampNs>(stamp.sec) * 1'000'000'000LL + static_cast<StampNs>(stamp.nanosec);
  return true;
}

builtin_interfaces::msg::Time stamp_to_ros(StampNs stamp_ns)
{
  const auto parts = adaptive_odom_filter::split_stamp_ns(stamp_ns);
  if (parts.sec == 0 && parts.nanosec == 0 && stamp_ns != 0) {
    throw std::runtime_error("timestamp cannot be represented by ROS builtin time");
  }
  builtin_interfaces::msg::Time result;
  result.sec = parts.sec;
  result.nanosec = parts.nanosec;
  return result;
}

bool finite_quaternion(const geometry_msgs::msg::Quaternion &q)
{
  if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w)) return false;
  const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
  return std::isfinite(norm) && norm > 1.0e-12 && std::abs(norm - 1.0) <= 1.0e-3;
}

bool valid_covariance(const Eigen::MatrixXd &input, std::string &reason)
{
  if (input.rows() <= 0 || input.rows() != input.cols()) { reason = "covariance_dimension"; return false; }
  if (!input.allFinite()) { reason = "nonfinite_covariance"; return false; }
  const double scale = 1.0 + input.norm();
  if ((input - input.transpose()).norm() > 1.0e-9 * scale) { reason = "materially_asymmetric_covariance"; return false; }
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(0.5 * (input + input.transpose()));
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) { reason = "covariance_eigendecomposition_failed"; return false; }
  if (solver.eigenvalues().minCoeff() < -1.0e-10 * scale) { reason = "indefinite_covariance"; return false; }
  if (solver.eigenvalues().maxCoeff() <= 0.0) { reason = "zero_covariance"; return false; }
  reason = "valid";
  return true;
}

std::string bool_text(bool value) { return value ? "true" : "false"; }

template<typename T>
void append_config(std::ostringstream &out, const char *name, const T &value)
{
  out << name << '=' << value << '\n';
}

}  // namespace

class AdaptiveOdomFilterNode final : public rclcpp::Node {
public:
  AdaptiveOdomFilterNode()
  : Node("adaptive_odom_filter")
  {
    load_parameters();
    setup_ros();
  }

  ~AdaptiveOdomFilterNode() override = default;

  void start_filter() { filter_.start(); }

  void finish_filter()
  {
    if (filter_.enableWheel) filter_.finish_channel(SourceKind::wheel);
    filter_.finish_stream();
    drain();
    filter_.finalize_stream("ros_executor_shutdown");
  }

private:
  AdaptiveOdomFilter filter_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr finish_service_;
  rclcpp::TimerBase::SharedPtr drain_timer_;

  std::string lidar_topic_, wheel_topic_, imu_topic_, output_topic_;
  std::string odom_frame_, base_frame_, expected_lidar_frame_, expected_wheel_frame_;
  std::string expected_lidar_child_, expected_wheel_child_, diagnostics_path_, mode_;
  bool enable_wheel_{false};
  bool enable_lidar_{true};
  bool enable_imu_indicator_{false};
  bool enable_imu_attitude_{false};
  bool source_anchor_{false};
  bool strict_frames_{true};
  bool infinite_wheel_{false};
  std::uint64_t lidar_source_sequence_{0};
  std::uint64_t wheel_source_sequence_{0};
  std::uint64_t imu_source_sequence_{0};
  std::string effective_hash_;

  template<typename T>
  void declare(const std::string &name, const T &value) { declare_parameter<T>(name, value); }

  void load_parameters()
  {
    declare("filter_version", std::string("v2_planar_direct_pose"));
    declare("mode", std::string("v2_lidar_only"));
    declare("enableFilter", true);
    declare("enableWheel", false);
    declare("enableLidar", true);
    declare("use_imu", false);
    declare("enable_imu_attitude_update", false);
    declare("enable_imu_gyro_indicator", false);
    declare("enableVisual", false);
    declare("wheel_use_vx", true);
    declare("wheel_use_wz", true);
    declare("source_anchored_mode", false);
    declare("source_anchor_on_conflict", true);
    declare("strict_frame_assertions", true);
    declare("expected_lidar_frame", std::string("camera_init"));
    declare("expected_lidar_child_frame", std::string("body"));
    declare("expected_wheel_frame", std::string("chassis_init"));
    declare("expected_wheel_child_frame", std::string("wheel_odom"));
    declare("odom_frame_id", std::string("chassis_init"));
    declare("base_frame_id", std::string("body"));
    declare("lidar_odom_topic", std::string("/Odometry"));
    declare("wheel_odom_topic", std::string("/corrected_wheel/odom"));
    declare("imu_topic", std::string("/livox/imu"));
    declare("filter_odom_topic", std::string("/filter_odom"));
    declare("measurement_reorder_window_sec", 0.05);
    declare("gyro_max_age_sec", 0.01);
    declare("process_accel_noise_density", 0.01);
    declare("process_angular_accel_noise_density", 0.01);
    declare("lidar_pose_scale", 1.0);
    declare("lidar_innovation_gate", 16.266236);
    declare("wheel_innovation_gate", 13.815511);
    declare("lidar_covariance_floor", 1.0e-9);
    declare("wheel_covariance_floor", 0.0);
    declare("wheel_vx_covariance_inflation", 1.0);
    declare("wheel_wz_covariance_inflation", 1.0);
    declare("lidar_missing_covariance", 0.25);
    declare("source_anchor_invalid_covariance", 1.0);
    declare("primary_robust_max_inflation", 1.0e6);
    declare("primary_recovery_reject_streak", 3);
    declare("initial_velocity_variance", 1.0);
    declare("initial_yaw_rate_variance", 1.0);
    declare("wheel_vx_scale", 1.0);
    declare("gamma_vx", 0.0);
    declare("gamma_omegaz", 0.0);
    declare("adaptive_disagreement_threshold", 0.0);
    declare("adaptive_max_variance", 1.0e6);
    declare("wheel_infinite_r", false);
    declare("diagnostics_enabled", true);
    declare("diagnostics_path", std::string(""));    declare("build_identity", std::string("unknown"));
    declare("launch_override", std::string(""));
    declare("runtime_mode", std::string("ros2_production"));
    declare("wheel_grid_period_sec", 0.05);
    declare("wheel_max_channel_skew_sec", 0.01);
    declare("wheel_max_channel_age_sec", 0.06);
    declare("merger_queue_size", 8192);
    declare("input_queue_depth", 8192);
    declare("output_queue_depth", 8192);


    const std::set<std::string> allowed = {
      "filter_version","mode","enableFilter","enableWheel","enableLidar","use_imu",
      "enable_imu_attitude_update","enable_imu_gyro_indicator","enableVisual","wheel_use_vx","wheel_use_wz",
      "source_anchored_mode","source_anchor_on_conflict","strict_frame_assertions","expected_lidar_frame",
      "expected_lidar_child_frame","expected_wheel_frame","expected_wheel_child_frame","odom_frame_id","base_frame_id",
      "lidar_odom_topic","wheel_odom_topic","imu_topic","filter_odom_topic","measurement_reorder_window_sec",
      "gyro_max_age_sec","process_accel_noise_density","process_angular_accel_noise_density","lidar_pose_scale",
      "lidar_innovation_gate","wheel_innovation_gate","lidar_covariance_floor","wheel_covariance_floor","wheel_vx_covariance_inflation","wheel_wz_covariance_inflation",
      "lidar_missing_covariance","source_anchor_invalid_covariance","primary_robust_max_inflation",
      "primary_recovery_reject_streak","initial_velocity_variance","initial_yaw_rate_variance","wheel_vx_scale",
      "gamma_vx","gamma_omegaz","adaptive_disagreement_threshold","adaptive_max_variance","wheel_infinite_r",
      "diagnostics_enabled","diagnostics_path","use_sim_time","build_identity","launch_override","runtime_mode","wheel_grid_period_sec","wheel_max_channel_skew_sec","wheel_max_channel_age_sec","merger_queue_size","input_queue_depth","output_queue_depth","use_sim_time"
    };
    for (const auto &item : get_node_parameters_interface()->get_parameter_overrides()) {
      if (allowed.find(item.first) == allowed.end()) throw std::runtime_error("unknown or unused v2 parameter: " + item.first);
    }

    if (get_parameter("filter_version").as_string() != "v2_planar_direct_pose") {
      throw std::runtime_error("unsupported filter_version");
    }
    mode_ = get_parameter("mode").as_string();
    const std::set<std::string> modes = {"v2_lidar_only","v2_lidar_statistical","v2_source_anchor","v2_no_wheel","v2_wheel_only","v2_fixed_fusion","v2_infinite_wheel","v2_adaptive_fusion"};
    if (modes.find(mode_) == modes.end()) throw std::runtime_error("unknown v2 mode");
    if (mode_ == "v2_adaptive_fusion") throw std::runtime_error("adaptive mode is prohibited before fixed-v2 evidence passes");
    if (get_parameter("enableVisual").as_bool()) throw std::runtime_error("visual fusion is unsupported in v2");

    enable_wheel_ = get_parameter("enableWheel").as_bool();
    enable_lidar_ = get_parameter("enableLidar").as_bool();
    enable_imu_indicator_ = get_parameter("enable_imu_gyro_indicator").as_bool() && get_parameter("use_imu").as_bool();
    enable_imu_attitude_ = get_parameter("enable_imu_attitude_update").as_bool();
    source_anchor_ = get_parameter("source_anchored_mode").as_bool();
    strict_frames_ = get_parameter("strict_frame_assertions").as_bool();
    expected_lidar_frame_ = get_parameter("expected_lidar_frame").as_string();
    expected_lidar_child_ = get_parameter("expected_lidar_child_frame").as_string();
    expected_wheel_frame_ = get_parameter("expected_wheel_frame").as_string();
    expected_wheel_child_ = get_parameter("expected_wheel_child_frame").as_string();
    odom_frame_ = get_parameter("odom_frame_id").as_string();
    base_frame_ = get_parameter("base_frame_id").as_string();
    lidar_topic_ = get_parameter("lidar_odom_topic").as_string();
    wheel_topic_ = get_parameter("wheel_odom_topic").as_string();
    imu_topic_ = get_parameter("imu_topic").as_string();
    output_topic_ = get_parameter("filter_odom_topic").as_string();
    infinite_wheel_ = get_parameter("wheel_infinite_r").as_bool();

    if (mode_ == "v2_lidar_only" || mode_ == "v2_source_anchor") { enable_wheel_ = false; source_anchor_ = true; }
    if (mode_ == "v2_lidar_statistical" || mode_ == "v2_no_wheel") { enable_wheel_ = false; source_anchor_ = false; }
    if (mode_ == "v2_wheel_only") { enable_wheel_ = true; enable_lidar_ = false; source_anchor_ = false; }
    if (mode_ == "v2_fixed_fusion") { enable_wheel_ = true; source_anchor_ = false; }
    if (mode_ == "v2_infinite_wheel") { enable_wheel_ = true; source_anchor_ = false; infinite_wheel_ = true; }
    if (!enable_lidar_ && !enable_wheel_) throw std::runtime_error("v2 requires at least one source");
    if (enable_wheel_ && !get_parameter("wheel_use_vx").as_bool() && !get_parameter("wheel_use_wz").as_bool()) throw std::runtime_error("wheel has no enabled rows");
    if (get_parameter("primary_recovery_reject_streak").as_int() <= 0) throw std::runtime_error("recovery streak must be positive");

    const double nonnegative[] = {
      get_parameter("measurement_reorder_window_sec").as_double(), get_parameter("gyro_max_age_sec").as_double(),
      get_parameter("process_accel_noise_density").as_double(), get_parameter("process_angular_accel_noise_density").as_double(),
      get_parameter("lidar_covariance_floor").as_double(), get_parameter("wheel_covariance_floor").as_double(),
      get_parameter("lidar_missing_covariance").as_double(), get_parameter("source_anchor_invalid_covariance").as_double(),
      get_parameter("gamma_vx").as_double(), get_parameter("gamma_omegaz").as_double(),
      get_parameter("adaptive_disagreement_threshold").as_double(), get_parameter("adaptive_max_variance").as_double()
    };
    for (const double value : nonnegative) if (!std::isfinite(value) || value < 0.0) throw std::runtime_error("invalid nonnegative v2 parameter");
    if (!std::isfinite(get_parameter("lidar_pose_scale").as_double()) || get_parameter("lidar_pose_scale").as_double() <= 0.0) throw std::runtime_error("invalid lidar_pose_scale");
    if (!std::isfinite(get_parameter("primary_robust_max_inflation").as_double()) || get_parameter("primary_robust_max_inflation").as_double() < 1.0) throw std::runtime_error("invalid primary inflation");
    if (!std::isfinite(get_parameter("initial_velocity_variance").as_double()) || get_parameter("initial_velocity_variance").as_double() <= 0.0 ||
        !std::isfinite(get_parameter("initial_yaw_rate_variance").as_double()) || get_parameter("initial_yaw_rate_variance").as_double() <= 0.0) throw std::runtime_error("invalid initial covariance");
    if (std::abs(get_parameter("wheel_vx_scale").as_double() - 1.0) > 0.0) throw std::runtime_error("wheel_vx_scale must be exactly one; producer owns physical scale");

    diagnostics_path_ = get_parameter("diagnostics_path").as_string();
    if (diagnostics_path_.empty()) diagnostics_path_ = "filter_v2_diagnostics_" + mode_ + ".jsonl";
    std::ostringstream config;
    append_config(config, "filter_version", get_parameter("filter_version").as_string());
    append_config(config, "mode", mode_); append_config(config, "enable_wheel", bool_text(enable_wheel_)); append_config(config, "enable_lidar", bool_text(enable_lidar_));
    append_config(config, "enable_filter", get_parameter("enableFilter").as_bool());
    append_config(config, "enable_visual", get_parameter("enableVisual").as_bool());
    append_config(config, "strict_frame_assertions", get_parameter("strict_frame_assertions").as_bool());
    append_config(config, "diagnostics_enabled", get_parameter("diagnostics_enabled").as_bool());
    append_config(config, "diagnostics_path", diagnostics_path_);
    append_config(config, "use_sim_time", get_parameter("use_sim_time").as_bool());
    append_config(config, "enable_imu", bool_text(enable_imu_indicator_ || enable_imu_attitude_));
    append_config(config, "enable_imu_attitude_update", bool_text(enable_imu_attitude_));
    append_config(config, "enable_imu_gyro_indicator", bool_text(enable_imu_indicator_));
    append_config(config, "wheel_use_vx", get_parameter("wheel_use_vx").as_bool());
    append_config(config, "wheel_use_wz", get_parameter("wheel_use_wz").as_bool());
    append_config(config, "source_anchor_on_conflict", get_parameter("source_anchor_on_conflict").as_bool());
    append_config(config, "wheel_infinite_r", infinite_wheel_);
    append_config(config, "runtime_mode", get_parameter("runtime_mode").as_string());
    append_config(config, "build_identity", get_parameter("build_identity").as_string());
    append_config(config, "launch_override", get_parameter("launch_override").as_string());
    append_config(config, "enable_imu_indicator", bool_text(enable_imu_indicator_)); append_config(config, "source_anchor", bool_text(source_anchor_));
    append_config(config, "expected_lidar_frame", expected_lidar_frame_); append_config(config, "expected_lidar_child", expected_lidar_child_);
    append_config(config, "expected_wheel_frame", expected_wheel_frame_); append_config(config, "expected_wheel_child", expected_wheel_child_);
    append_config(config, "odom_frame", odom_frame_); append_config(config, "base_frame", base_frame_);
    append_config(config, "lidar_topic", lidar_topic_); append_config(config, "wheel_topic", wheel_topic_); append_config(config, "imu_topic", imu_topic_);
    for (const char *name : {"wheel_grid_period_sec","wheel_max_channel_skew_sec","wheel_max_channel_age_sec","measurement_reorder_window_sec","gyro_max_age_sec","process_accel_noise_density","process_angular_accel_noise_density",
      "lidar_pose_scale","lidar_innovation_gate","wheel_innovation_gate","lidar_covariance_floor","wheel_covariance_floor","wheel_vx_covariance_inflation","wheel_wz_covariance_inflation",
      "lidar_missing_covariance","source_anchor_invalid_covariance","primary_robust_max_inflation","initial_velocity_variance",
      "initial_yaw_rate_variance","wheel_vx_scale","gamma_vx","gamma_omegaz","adaptive_disagreement_threshold","adaptive_max_variance"}) {
      append_config(config, name, get_parameter(name).as_double());
    }
    append_config(config, "merger_queue_size", get_parameter("merger_queue_size").as_int());
    append_config(config, "input_queue_depth", get_parameter("input_queue_depth").as_int());
    append_config(config, "output_queue_depth", get_parameter("output_queue_depth").as_int());
    append_config(config, "input_qos", "reliable_volatile");
    append_config(config, "output_qos", "reliable_volatile");
    append_config(config, "event_merger_policy", "per_channel_watermark_bounded_lateness");
    effective_hash_ = adaptive_odom_filter::sha256_hex(config.str());

    filter_.enableImu = enable_imu_indicator_ || enable_imu_attitude_;
    filter_.enableImuGyroIndicator = enable_imu_indicator_;
    filter_.enableImuAttitudeUpdate = enable_imu_attitude_;
    filter_.enableWheel = enable_wheel_; filter_.enableLidar = enable_lidar_; filter_.enableVisual = false;
    filter_.wheelUseVx = get_parameter("wheel_use_vx").as_bool(); filter_.wheelUseWz = get_parameter("wheel_use_wz").as_bool();
    filter_.sourceAnchoredMode = source_anchor_; filter_.sourceAnchoredOnConflict = get_parameter("source_anchor_on_conflict").as_bool();
    filter_.measurementReorderWindowSec = get_parameter("measurement_reorder_window_sec").as_double(); filter_.gyroMaxAgeSec = get_parameter("gyro_max_age_sec").as_double();
    filter_.mergerQueueSize = static_cast<std::size_t>(get_parameter("merger_queue_size").as_int());
    filter_.processAccelNoiseDensity = get_parameter("process_accel_noise_density").as_double(); filter_.processAngularAccelNoiseDensity = get_parameter("process_angular_accel_noise_density").as_double();
    filter_.lidarPoseScale = get_parameter("lidar_pose_scale").as_double(); filter_.lidarInnovationGate = get_parameter("lidar_innovation_gate").as_double(); filter_.wheelInnovationGate = get_parameter("wheel_innovation_gate").as_double();
    filter_.lidarCovarianceFloor = get_parameter("lidar_covariance_floor").as_double(); filter_.wheelCovarianceFloor = get_parameter("wheel_covariance_floor").as_double(); filter_.wheelVxCovarianceInflation = get_parameter("wheel_vx_covariance_inflation").as_double(); filter_.wheelWzCovarianceInflation = get_parameter("wheel_wz_covariance_inflation").as_double(); filter_.lidarMissingCovariance = get_parameter("lidar_missing_covariance").as_double();
    filter_.sourceAnchorInvalidCovariance = get_parameter("source_anchor_invalid_covariance").as_double(); filter_.primaryRobustMaxInflation = get_parameter("primary_robust_max_inflation").as_double();
    filter_.primaryRecoveryRejectStreak = static_cast<std::uint64_t>(get_parameter("primary_recovery_reject_streak").as_int());
    filter_.initialVelocityVariance = get_parameter("initial_velocity_variance").as_double(); filter_.initialYawRateVariance = get_parameter("initial_yaw_rate_variance").as_double();
    filter_.wheelVxScale = get_parameter("wheel_vx_scale").as_double(); filter_.gamma_vx = get_parameter("gamma_vx").as_double(); filter_.gamma_omegaz = get_parameter("gamma_omegaz").as_double();
    filter_.adaptiveDisagreementThreshold = get_parameter("adaptive_disagreement_threshold").as_double(); filter_.adaptiveMaxVariance = get_parameter("adaptive_max_variance").as_double();
    filter_.wheelInfiniteR = infinite_wheel_;
    filter_.configure_diagnostics(get_parameter("diagnostics_enabled").as_bool(), diagnostics_path_, effective_hash_, config.str());
  }

  void setup_ros()
  {
    rclcpp::QoS input_qos(rclcpp::KeepLast(static_cast<std::size_t>(get_parameter("input_queue_depth").as_int())));
    input_qos.reliable(); input_qos.durability_volatile();
    rclcpp::QoS output_qos(rclcpp::KeepLast(static_cast<std::size_t>(get_parameter("output_queue_depth").as_int())));
    output_qos.reliable(); output_qos.durability_volatile();
    if (enable_lidar_) lidar_sub_ = create_subscription<nav_msgs::msg::Odometry>(lidar_topic_, input_qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { lidar_callback(msg); });
    if (enable_wheel_) wheel_sub_ = create_subscription<nav_msgs::msg::Odometry>(wheel_topic_, input_qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { wheel_callback(msg); });
    if (enable_imu_indicator_ || enable_imu_attitude_) imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic_, input_qos, [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) { imu_callback(msg); });
    publisher_ = create_publisher<nav_msgs::msg::Odometry>(output_topic_, output_qos);
    finish_service_ = create_service<std_srvs::srv::Trigger>("/adaptive_odom_filter/finish_stream",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr, const std_srvs::srv::Trigger::Response::SharedPtr response) {
        if (filter_.enableWheel) filter_.finish_channel(SourceKind::wheel); filter_.finish_stream(); drain(); const auto summary = filter_.finalize_stream("explicit_finish_handshake");
        response->success = summary.complete; response->message = summary.close_reason;
      });
    drain_timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { drain(); });
    RCLCPP_INFO(get_logger(), "v2 mode=%s effective_config_sha256=%s input_qos=reliable/8192", mode_.c_str(), effective_hash_.c_str());
  }

  bool parse_stamp(const builtin_interfaces::msg::Time &stamp, SourceKind source, std::uint64_t source_sequence, StampNs &value)
  {
    std::string reason;
    if (stamp_from_ros(stamp, value, reason)) return true;
    filter_.record_adapter_rejection(source, std::nullopt, reason, source_sequence, "ros_adapter", RawStampFields{stamp.sec, stamp.nanosec});
    return false;
  }

  bool check_frames(const std::string &frame, const std::string &child, const std::string &expected_frame,
                    const std::string &expected_child, SourceKind source, StampNs stamp, std::uint64_t source_sequence, RawStampFields raw_stamp)
  {
    if (!strict_frames_ || (frame == expected_frame && child == expected_child)) return true;
    filter_.record_adapter_rejection(source, stamp, "frame_contract_rejected", source_sequence, "ros_adapter", raw_stamp);
    return false;
  }

  void lidar_callback(const nav_msgs::msg::Odometry::ConstSharedPtr &message)
  {
    const std::uint64_t source_sequence = lidar_source_sequence_++;
    StampNs stamp{};
    if (!parse_stamp(message->header.stamp, SourceKind::lidar, source_sequence, stamp)) return;
    if (!check_frames(message->header.frame_id, message->child_frame_id, expected_lidar_frame_, expected_lidar_child_, SourceKind::lidar, stamp, source_sequence, RawStampFields{message->header.stamp.sec, message->header.stamp.nanosec})) return;
    if (!finite_quaternion(message->pose.pose.orientation) ||
        !std::isfinite(message->pose.pose.position.x) || !std::isfinite(message->pose.pose.position.y) || !std::isfinite(message->pose.pose.position.z)) {
      filter_.record_adapter_rejection(SourceKind::lidar, stamp, "nonfinite_lidar_pose", source_sequence); return;
    }
    double roll{}, pitch{}, yaw{};
    tf2::Quaternion q(message->pose.pose.orientation.x, message->pose.pose.orientation.y, message->pose.pose.orientation.z, message->pose.pose.orientation.w);
    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
    Eigen::VectorXd measurement(6);
    measurement << message->pose.pose.position.x, message->pose.pose.position.y, message->pose.pose.position.z, roll, pitch, yaw;
    Eigen::MatrixXd covariance(6, 6);
    for (int i = 0; i < 6; ++i) for (int j = 0; j < 6; ++j) covariance(i, j) = message->pose.covariance[6*i+j];
    bool missing = true;
    for (int i = 0; i < 36; ++i) missing = missing && message->pose.covariance[i] == -1.0;
    std::string covariance_reason;
    const CovarianceStatus status = missing ? CovarianceStatus::missing :
      (valid_covariance(covariance, covariance_reason) ? CovarianceStatus::valid : CovarianceStatus::invalid);
    if (missing) covariance_reason = "missing_covariance";
    filter_.correction_lidar_data(std::move(measurement), std::move(covariance), 0.0,
      message->twist.twist.linear.x, message->twist.twist.angular.x, false, stamp, status, covariance_reason,
      source_sequence, "ros_fastlio");
  }

  void wheel_callback(const nav_msgs::msg::Odometry::ConstSharedPtr &message)
  {
    const std::uint64_t source_sequence = wheel_source_sequence_++;
    StampNs stamp{};
    if (!parse_stamp(message->header.stamp, SourceKind::wheel, source_sequence, stamp)) return;
    if (!check_frames(message->header.frame_id, message->child_frame_id, expected_wheel_frame_, expected_wheel_child_, SourceKind::wheel, stamp, source_sequence, RawStampFields{message->header.stamp.sec, message->header.stamp.nanosec})) return;
    if (!std::isfinite(message->twist.twist.linear.x) || !std::isfinite(message->twist.twist.linear.y) || !std::isfinite(message->twist.twist.angular.z)) {
      filter_.record_adapter_rejection(SourceKind::wheel, stamp, "nonfinite_wheel_measurement", source_sequence); return;
    }
    Eigen::VectorXd measurement(3); measurement << message->twist.twist.linear.x, message->twist.twist.linear.y, message->twist.twist.angular.z;
    const int indices[3] = {0, 1, 5}; Eigen::MatrixXd covariance(3, 3);
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) covariance(i,j) = message->twist.covariance[6*indices[i]+indices[j]];
    std::string reason; valid_covariance(covariance, reason);
    filter_.correction_wheel_data(std::move(measurement), std::move(covariance), 0.0, std::numeric_limits<double>::quiet_NaN(), stamp,
      source_sequence, reason, "ros_corrected_wheel");
  }

  void imu_callback(const sensor_msgs::msg::Imu::ConstSharedPtr &message)
  {
    const std::uint64_t source_sequence = imu_source_sequence_++;
    StampNs stamp{};
    if (!parse_stamp(message->header.stamp, SourceKind::imu, source_sequence, stamp)) return;
    if (enable_imu_indicator_ && !std::isfinite(message->angular_velocity.z)) {
      filter_.record_adapter_rejection(SourceKind::imu, stamp, "nonfinite_gyro_indicator", source_sequence); return;
    }
    Eigen::VectorXd measurement = Eigen::VectorXd::Zero(9);
    measurement(5) = message->angular_velocity.z;
    Eigen::MatrixXd covariance = Eigen::MatrixXd::Identity(9, 9);
    covariance(8, 8) = message->orientation_covariance[8];
    filter_.correction_imu_data(std::move(measurement), std::move(covariance), 0.0, stamp, source_sequence, "ros_imu");
  }

  void drain()
  {
    if (!publisher_) return;
    AdaptiveOdomFilter::StateSnapshot snapshot;
    while (filter_.pop_state_snapshot(snapshot)) {
      try {
        nav_msgs::msg::Odometry output;
        output.header.stamp = stamp_to_ros(snapshot.timestamp_ns);
        output.header.frame_id = odom_frame_;
        output.child_frame_id = base_frame_;
        output.pose.pose.position.x = snapshot.native_state(0);
        output.pose.pose.position.y = snapshot.native_state(1);
        tf2::Quaternion q; q.setRPY(0.0, 0.0, snapshot.native_state(2));
        output.pose.pose.orientation.x = q.x(); output.pose.pose.orientation.y = q.y();
        output.pose.pose.orientation.z = q.z(); output.pose.pose.orientation.w = q.w();
        output.twist.twist.linear.x = snapshot.native_state(3);
        output.twist.twist.angular.z = snapshot.native_state(4);
        publisher_->publish(output);
        filter_.mark_publish_result(true);
      } catch (const std::exception &error) {
        filter_.mark_publish_result(false);
        RCLCPP_ERROR(get_logger(), "state publication failed: %s", error.what());
      }
    }
  }
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<AdaptiveOdomFilterNode>();
    node->start_filter();
    rclcpp::spin(node);
    node->finish_filter();
  } catch (const std::exception &error) {
    std::fprintf(stderr, "adaptive_odom_filter startup/shutdown failure: %s\n", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
