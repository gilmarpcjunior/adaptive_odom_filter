#include <adaptive_odom_filter/ekf_adaptive_tools.h>

#include <Eigen/Eigenvalues>
#include <unsupported/Eigen/MatrixFunctions>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace adaptive_odom_filter {
namespace {

constexpr double kSymTol = 1.0e-9;
constexpr double kPsdTol = 1.0e-10;
constexpr double kSMin = 1.0e-14;
constexpr double kConditionLimit = 1.0e12;
constexpr double kPi = 3.141592653589793238462643383279502884;

inline double wrap_angle(double value)
{
  return std::atan2(std::sin(value), std::cos(value));
}

void json_num(std::ostream &out, double value)
{
  if (std::isfinite(value)) {
    out << std::setprecision(17) << value;
  } else {
    out << "null";
  }
}

void json_string(std::ostream &out, const std::string &value)
{
  out << '"';
  for (const char c : value) {
    if (c == '"' || c == '\\') {
      out << '\\';
    }
    out << c;
  }
  out << '"';
}

void json_optional_u64(std::ostream &out, const std::optional<std::uint64_t> &value)
{
  if (value) {
    out << *value;
  } else {
    out << "null";
  }
}

void json_vector(std::ostream &out, const Eigen::VectorXd &value)
{
  out << '[';
  for (Eigen::Index i = 0; i < value.size(); ++i) {
    if (i) out << ',';
    json_num(out, value(i));
  }
  out << ']';
}

void json_matrix(std::ostream &out, const Eigen::MatrixXd &value)
{
  out << '[';
  for (Eigen::Index i = 0; i < value.rows(); ++i) {
    if (i) out << ',';
    out << '[';
    for (Eigen::Index j = 0; j < value.cols(); ++j) {
      if (j) out << ',';
      json_num(out, value(i, j));
    }
    out << ']';
  }
  out << ']';
}

bool validate_psd(const Eigen::MatrixXd &input, Eigen::MatrixXd &output, double floor)
{
  if (input.rows() <= 0 || input.rows() != input.cols() || !input.allFinite()) {
    return false;
  }
  const double scale = 1.0 + input.norm();
  if ((input - input.transpose()).norm() > kSymTol * scale) {
    return false;
  }
  const Eigen::MatrixXd symmetric = 0.5 * (input + input.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(symmetric);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
    return false;
  }
  if (solver.eigenvalues().minCoeff() < -kPsdTol * scale || solver.eigenvalues().maxCoeff() <= 0.0) {
    return false;
  }
  output = symmetric;
  if (floor > 0.0) {
    const Eigen::VectorXd eigenvalues = solver.eigenvalues().cwiseMax(floor);
    output = solver.eigenvectors() * eigenvalues.asDiagonal() * solver.eigenvectors().transpose();
    output = 0.5 * (output + output.transpose());
  }
  return output.allFinite();
}

struct ArcTerms {
  double sinc{1.0};
  double cosc{0.0};
  double dsinc{0.0};
  double dcosc{0.5};
};

ArcTerms arc_terms(double angle)
{
  ArcTerms terms;
  if (std::abs(angle) < 1.0e-4) {
    const double a2 = angle * angle;
    const double a3 = a2 * angle;
    const double a4 = a2 * a2;
    const double a5 = a4 * angle;
    terms.sinc = 1.0 - a2 / 6.0 + a4 / 120.0;
    terms.cosc = angle / 2.0 - a3 / 24.0 + a5 / 720.0;
    terms.dsinc = -angle / 3.0 + a3 / 30.0 - a5 / 840.0;
    terms.dcosc = 0.5 - a2 / 8.0 + a4 / 144.0;
  } else {
    terms.sinc = std::sin(angle) / angle;
    terms.cosc = (1.0 - std::cos(angle)) / angle;
    terms.dsinc = (angle * std::cos(angle) - std::sin(angle)) / (angle * angle);
    terms.dcosc = (angle * std::sin(angle) - (1.0 - std::cos(angle))) / (angle * angle);
  }
  return terms;
}

Eigen::Matrix3d rpy_rotation(const Eigen::Vector3d &rpy)
{
  return Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()).toRotationMatrix() *
         Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()).toRotationMatrix() *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()).toRotationMatrix();
}

// Small self-contained SHA-256 implementation. It keeps configuration and
// canonical trace identity independent of platform hash implementations.
class Sha256 {
public:
  Sha256()
  : state_{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
           0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u} {}

  void update(std::string_view data)
  {
    for (const unsigned char byte : data) {
      buffer_[buffer_length_++] = byte;
      if (buffer_length_ == 64) {
        transform(buffer_.data());
        bit_length_ += 512;
        buffer_length_ = 0;
      }
    }
  }

  std::string final()
  {
    const std::uint64_t total_bits = bit_length_ + buffer_length_ * 8;
    buffer_[buffer_length_++] = 0x80;
    while (buffer_length_ != 56) {
      if (buffer_length_ == 64) {
        transform(buffer_.data());
        buffer_length_ = 0;
      }
      buffer_[buffer_length_++] = 0;
    }
    for (int i = 7; i >= 0; --i) {
      buffer_[buffer_length_++] = static_cast<unsigned char>((total_bits >> (i * 8)) & 0xffu);
    }
    transform(buffer_.data());

    std::ostringstream out;
    out << std::hex << std::setfill('0');
    for (const std::uint32_t word : state_) {
      out << std::setw(8) << word;
    }
    return out.str();
  }

private:
  static constexpr std::array<std::uint32_t, 64> k = {
    0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
    0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
    0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
    0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
    0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
    0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
    0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
    0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u};

  static std::uint32_t rotr(std::uint32_t x, std::uint32_t n) { return (x >> n) | (x << (32 - n)); }

  void transform(const unsigned char *chunk)
  {
    std::array<std::uint32_t, 64> words{};
    for (int i = 0; i < 16; ++i) {
      words[i] = (static_cast<std::uint32_t>(chunk[i * 4]) << 24) |
                 (static_cast<std::uint32_t>(chunk[i * 4 + 1]) << 16) |
                 (static_cast<std::uint32_t>(chunk[i * 4 + 2]) << 8) |
                 static_cast<std::uint32_t>(chunk[i * 4 + 3]);
    }
    for (int i = 16; i < 64; ++i) {
      const std::uint32_t s0 = rotr(words[i - 15], 7) ^ rotr(words[i - 15], 18) ^ (words[i - 15] >> 3);
      const std::uint32_t s1 = rotr(words[i - 2], 17) ^ rotr(words[i - 2], 19) ^ (words[i - 2] >> 10);
      words[i] = words[i - 16] + s0 + words[i - 7] + s1;
    }
    std::uint32_t a=state_[0],b=state_[1],c=state_[2],d=state_[3],e=state_[4],f=state_[5],g=state_[6],h=state_[7];
    for (int i = 0; i < 64; ++i) {
      const std::uint32_t S1 = rotr(e,6) ^ rotr(e,11) ^ rotr(e,25);
      const std::uint32_t ch = (e & f) ^ ((~e) & g);
      const std::uint32_t temp1 = h + S1 + ch + k[i] + words[i];
      const std::uint32_t S0 = rotr(a,2) ^ rotr(a,13) ^ rotr(a,22);
      const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      const std::uint32_t temp2 = S0 + maj;
      h=g; g=f; f=e; e=d+temp1; d=c; c=b; b=a; a=temp1+temp2;
    }
    state_[0]+=a; state_[1]+=b; state_[2]+=c; state_[3]+=d;
    state_[4]+=e; state_[5]+=f; state_[6]+=g; state_[7]+=h;
  }

  std::array<std::uint32_t, 8> state_;
  std::array<unsigned char, 64> buffer_{};
  std::size_t buffer_length_{0};
  std::uint64_t bit_length_{0};
};

}  // namespace

const char *source_name(SourceKind source)
{
  switch (source) {
    case SourceKind::imu: return "imu";
    case SourceKind::wheel: return "wheel";
    case SourceKind::visual: return "visual";
    case SourceKind::lidar: return "lidar";
  }
  return "unknown";
}

const char *decision_name(UpdateDecision decision)
{
  switch (decision) {
    case UpdateDecision::initialized: return "initialized";
    case UpdateDecision::processed: return "processed";
    case UpdateDecision::robust: return "robust";
    case UpdateDecision::source_anchored: return "source_anchored";
    case UpdateDecision::recovered: return "recovered";
    case UpdateDecision::prediction_only: return "prediction_only";
    case UpdateDecision::rejected: return "rejected";
    case UpdateDecision::invalid: return "invalid";
    case UpdateDecision::failed: return "failed";
  }
  return "failed";
}

const char *lifecycle_name(LifecycleState lifecycle)
{
  switch (lifecycle) {
    case LifecycleState::uninitialized: return "uninitialized";
    case LifecycleState::initialized: return "initialized";
    case LifecycleState::running: return "running";
    case LifecycleState::finished: return "finished";
    case LifecycleState::failed: return "failed";
  }
  return "failed";
}

const char *execution_name(ExecutionState execution)
{
  switch (execution) {
    case ExecutionState::constructed: return "constructed";
    case ExecutionState::accepting: return "accepting";
    case ExecutionState::finishing: return "finishing";
    case ExecutionState::finished: return "finished";
    case ExecutionState::failed: return "failed";
  }
  return "failed";
}

std::string sha256_hex(std::string_view bytes)
{
  Sha256 digest;
  digest.update(bytes);
  return digest.final();
}


namespace {

std::string hex_encode(std::string_view value)
{
  std::ostringstream out;
  out << std::hex << std::setfill('0');
  for (const unsigned char byte : value) out << std::setw(2) << static_cast<unsigned int>(byte);
  return out.str();
}

std::string hex_decode(std::string_view value)
{
  if (value.size() % 2 != 0) return {};
  std::string result;
  result.reserve(value.size() / 2);
  for (std::size_t i = 0; i < value.size(); i += 2) {
    unsigned int byte = 0;
    std::istringstream in(std::string(value.substr(i, 2)));
    in >> std::hex >> byte;
    if (in.fail()) return {};
    result.push_back(static_cast<char>(byte));
  }
  return result;
}

std::string encode_matrix(const Eigen::MatrixXd &matrix)
{
  std::ostringstream out;
  out << matrix.rows() << ',' << matrix.cols() << ':' << std::setprecision(17);
  for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
    for (Eigen::Index column = 0; column < matrix.cols(); ++column) {
      if (row || column) out << ',';
      if (std::isfinite(matrix(row, column))) out << matrix(row, column);
      else if (std::isnan(matrix(row, column))) out << "nan";
      else out << (matrix(row, column) > 0.0 ? "inf" : "-inf");
    }
  }
  return out.str();
}

bool decode_matrix(std::string_view encoded, Eigen::MatrixXd &matrix)
{
  const std::size_t colon = encoded.find(':');
  const std::size_t comma = encoded.find(',');
  if (colon == std::string_view::npos || comma == std::string_view::npos || comma > colon) return false;
  const int rows = std::stoi(std::string(encoded.substr(0, comma)));
  const int columns = std::stoi(std::string(encoded.substr(comma + 1, colon - comma - 1)));
  if (rows < 0 || columns < 0) return false;
  matrix = Eigen::MatrixXd::Zero(rows, columns);
  std::string values(encoded.substr(colon + 1));
  std::stringstream input(values);
  std::string token;
  std::size_t index = 0;
  while (std::getline(input, token, ',')) {
    if (token.empty() && rows * columns == 0) continue;
    if (index >= static_cast<std::size_t>(rows * columns)) return false;
    if (columns == 0) return false;
    matrix(static_cast<Eigen::Index>(index / static_cast<std::size_t>(columns)),
           static_cast<Eigen::Index>(index % static_cast<std::size_t>(columns))) = std::stod(token);
    ++index;
  }
  return index == static_cast<std::size_t>(rows * columns);
}

std::vector<std::string> split_pipe(std::string_view encoded)
{
  std::vector<std::string> fields;
  std::stringstream input{std::string(encoded)};
  std::string field;
  while (std::getline(input, field, '|')) fields.push_back(field);
  return fields;
}

}  // namespace

std::string serialize_canonical_event(const CanonicalEvent &event)
{
  std::ostringstream out;
  out << "v2event|" << static_cast<int>(event.source) << '|' << event.timestamp_ns << '|';
  if (event.source_sequence) out << *event.source_sequence; else out << '-';
  out << '|';
  if (event.event_sequence) out << *event.event_sequence; else out << '-';
  out << '|' << event.adapter_sequence << '|' << hex_encode(event.producer_id)
      << '|' << std::setprecision(17) << event.source_dt << '|' << event.corner
      << '|' << event.surf << '|' << event.average_intensity << '|';
  if (std::isfinite(event.omegaz_imu)) out << event.omegaz_imu; else out << "nan";
  out << '|' << (event.covariance_is_twist ? 1 : 0) << '|'
      << static_cast<int>(event.covariance_status) << '|'
      << hex_encode(event.covariance_reason) << '|' << encode_matrix(event.measurement)
      << '|' << encode_matrix(event.covariance) << '|';
  if (event.original_stamp) out << event.original_stamp->sec << ',' << event.original_stamp->nanosec;
  else out << '-';
  return out.str();
}

bool deserialize_canonical_event(std::string_view encoded, CanonicalEvent &event)
{
  try {
    const auto fields = split_pipe(encoded);
    if (fields.size() != 18 || fields[0] != "v2event") return false;
    event = CanonicalEvent{};
    event.source = static_cast<SourceKind>(std::stoi(fields[1]));
    event.timestamp_ns = static_cast<StampNs>(std::stoll(fields[2]));
    if (fields[3] != "-") event.source_sequence = std::stoull(fields[3]);
    if (fields[4] != "-") event.event_sequence = std::stoull(fields[4]);
    event.adapter_sequence = std::stoull(fields[5]);
    event.producer_id = hex_decode(fields[6]);
    event.source_dt = std::stod(fields[7]);
    event.corner = std::stod(fields[8]);
    event.surf = std::stod(fields[9]);
    event.average_intensity = std::stod(fields[10]);
    event.omegaz_imu = std::stod(fields[11]);
    event.covariance_is_twist = std::stoi(fields[12]) != 0;
    event.covariance_status = static_cast<CovarianceStatus>(std::stoi(fields[13]));
    event.covariance_reason = hex_decode(fields[14]);
    Eigen::MatrixXd measurement_matrix;
    if (!decode_matrix(fields[15], measurement_matrix) || !decode_matrix(fields[16], event.covariance) ||
        measurement_matrix.cols() != 1) return false;
    event.measurement = measurement_matrix.col(0);
    if (fields[17] != "-") {
      const std::size_t comma = fields[17].find(',');
      if (comma == std::string::npos) return false;
      event.original_stamp = RawStampFields{
        static_cast<std::int32_t>(std::stol(fields[17].substr(0, comma))),
        static_cast<std::uint32_t>(std::stoul(fields[17].substr(comma + 1)))};
    }
    return true;
  } catch (...) {
    return false;
  }
}

void EventTimeMerger::configure(
  const std::vector<SourceKind> &required_channels, StampNs bounded_lateness_ns, std::size_t max_queue_size)
{
  required_channels_ = required_channels;
  bounded_lateness_ns_ = std::max<StampNs>(0, bounded_lateness_ns);
  max_queue_size_ = std::max<std::size_t>(1, max_queue_size);
  watermark_ns_.fill(0);
  have_watermark_.fill(false);
  finished_.fill(false);
  pending_.clear();
  stats_ = {};
  have_released_stamp_ = false;
  last_released_stamp_ns_ = 0;
}

bool EventTimeMerger::required(SourceKind source) const
{
  return std::find(required_channels_.begin(), required_channels_.end(), source) != required_channels_.end();
}

bool EventTimeMerger::event_less(const CanonicalEvent &a, const CanonicalEvent &b)
{
  if (a.timestamp_ns != b.timestamp_ns) return a.timestamp_ns < b.timestamp_ns;
  if (a.source != b.source) return static_cast<int>(a.source) < static_cast<int>(b.source);
  return a.event_sequence.value_or(a.adapter_sequence) < b.event_sequence.value_or(b.adapter_sequence);
}

bool EventTimeMerger::submit(CanonicalEvent event, std::string &reason)
{
  ++stats_.submitted;
  const int index = static_cast<int>(event.source);
  if (index < 0 || index >= static_cast<int>(watermark_ns_.size())) {
    reason = "unknown_event_channel";
    return false;
  }
  if (finished_[index]) {
    ++stats_.rejected_finished;
    reason = "finished_channel";
    return false;
  }
  if (have_released_stamp_ && event.timestamp_ns < last_released_stamp_ns_) {
    ++stats_.rejected_late;
    reason = "late_beyond_watermark";
    return false;
  }
  if (pending_.size() >= max_queue_size_) {
    ++stats_.rejected_pressure;
    reason = "merger_queue_pressure";
    return false;
  }
  if (!have_watermark_[index] || event.timestamp_ns > watermark_ns_[index]) {
    watermark_ns_[index] = event.timestamp_ns;
    have_watermark_[index] = true;
  }
  pending_.push_back(std::move(event));
  reason = "accepted";
  return true;
}

bool EventTimeMerger::ready_for(const CanonicalEvent &event) const
{
  StampNs minimum_watermark = std::numeric_limits<StampNs>::max();
  bool have_active_channel = false;
  for (const SourceKind source : required_channels_) {
    const int index = static_cast<int>(source);
    if (finished_[index]) continue;
    have_active_channel = true;
    if (!have_watermark_[index]) return false;
    minimum_watermark = std::min(minimum_watermark, watermark_ns_[index]);
  }
  if (!have_active_channel) return true;
  const long double safe_stamp = static_cast<long double>(minimum_watermark) -
    static_cast<long double>(bounded_lateness_ns_);
  return static_cast<long double>(event.timestamp_ns) <= safe_stamp;
}

std::vector<CanonicalEvent> EventTimeMerger::release_ready()
{
  std::vector<CanonicalEvent> released;
  std::stable_sort(pending_.begin(), pending_.end(), event_less);
  while (!pending_.empty() && ready_for(pending_.front())) {
    CanonicalEvent event = std::move(pending_.front());
    pending_.erase(pending_.begin());
    if (!have_released_stamp_ || event.timestamp_ns >= last_released_stamp_ns_) {
      last_released_stamp_ns_ = event.timestamp_ns;
      have_released_stamp_ = true;
    }
    released.push_back(std::move(event));
    ++stats_.released;
  }
  return released;
}

void EventTimeMerger::finish_channel(SourceKind source)
{
  const int index = static_cast<int>(source);
  if (index >= 0 && index < static_cast<int>(finished_.size())) finished_[index] = true;
}

std::vector<CanonicalEvent> EventTimeMerger::finish_all()
{
  finished_.fill(true);
  return release_ready();
}

std::string EventTimeMerger::policy_description() const
{
  std::ostringstream out;
  out << "required_channels=";
  for (std::size_t i = 0; i < required_channels_.size(); ++i) {
    if (i) out << ',';
    out << source_name(required_channels_[i]);
  }
  out << ";bounded_lateness_ns=" << bounded_lateness_ns_
      << ";equal_timestamp_order=source_enum_then_event_sequence"
      << ";first_event=channel_watermark_required"
      << ";inactive_or_finished=does_not_block"
      << ";tail_flush=finish_all_then_timestamp_order";
  return out.str();
}


NativeState AdaptiveOdomFilter::ctrv_transition(const NativeState &prior, double dt)
{
  NativeState next = prior;
  if (!(dt > 0.0) || !std::isfinite(dt) || !prior.allFinite()) return next;
  const double psi = prior(static_cast<int>(StateIndex::yaw));
  const double v = prior(static_cast<int>(StateIndex::v));
  const double wz = prior(static_cast<int>(StateIndex::wz));
  const ArcTerms terms = arc_terms(wz * dt);
  const double c = std::cos(psi), s = std::sin(psi);
  const double dx = v * dt * (c * terms.sinc - s * terms.cosc);
  const double dy = v * dt * (s * terms.sinc + c * terms.cosc);
  next(static_cast<int>(StateIndex::px)) += dx;
  next(static_cast<int>(StateIndex::py)) += dy;
  next(static_cast<int>(StateIndex::yaw)) = wrap_angle(psi + wz * dt);
  return next;
}

NativeCovariance AdaptiveOdomFilter::ctrv_jacobian(const NativeState &prior, double dt)
{
  NativeCovariance F = NativeCovariance::Identity();
  if (!(dt > 0.0) || !std::isfinite(dt) || !prior.allFinite()) return F;
  const double psi = prior(static_cast<int>(StateIndex::yaw));
  const double v = prior(static_cast<int>(StateIndex::v));
  const double wz = prior(static_cast<int>(StateIndex::wz));
  const ArcTerms terms = arc_terms(wz * dt);
  const double c = std::cos(psi), s = std::sin(psi);
  const double dx = v * dt * (c * terms.sinc - s * terms.cosc);
  const double dy = v * dt * (s * terms.sinc + c * terms.cosc);
  const double dwx = v * dt * dt * (c * terms.dsinc - s * terms.dcosc);
  const double dwy = v * dt * dt * (s * terms.dsinc + c * terms.dcosc);
  F(static_cast<int>(StateIndex::px), static_cast<int>(StateIndex::yaw)) = -dy;
  F(static_cast<int>(StateIndex::py), static_cast<int>(StateIndex::yaw)) = dx;
  F(static_cast<int>(StateIndex::px), static_cast<int>(StateIndex::v)) = dt * (c * terms.sinc - s * terms.cosc);
  F(static_cast<int>(StateIndex::py), static_cast<int>(StateIndex::v)) = dt * (s * terms.sinc + c * terms.cosc);
  F(static_cast<int>(StateIndex::px), static_cast<int>(StateIndex::wz)) = dwx;
  F(static_cast<int>(StateIndex::py), static_cast<int>(StateIndex::wz)) = dwy;
  F(static_cast<int>(StateIndex::yaw), static_cast<int>(StateIndex::wz)) = dt;
  return F;
}

NativeCovariance AdaptiveOdomFilter::process_noise_covariance(
  const NativeState &prior, double dt, double qa, double qw)
{
  NativeCovariance zero = NativeCovariance::Zero();
  if (!(dt > 0.0) || !std::isfinite(dt) || !prior.allFinite() ||
      !std::isfinite(qa) || !std::isfinite(qw) || qa < 0.0 || qw < 0.0) return zero;

  // Continuous model: p_dot=[v cos(psi),v sin(psi)], psi_dot=wz,
  // v_dot=n_a, wz_dot=n_alpha. F and Q use the same prior linearization.
  Eigen::Matrix<double, 5, 5> A = Eigen::Matrix<double, 5, 5>::Zero();
  const double psi = prior(static_cast<int>(StateIndex::yaw));
  const double v = prior(static_cast<int>(StateIndex::v));
  A(0, 2) = -v * std::sin(psi); A(0, 3) = std::cos(psi);
  A(1, 2) =  v * std::cos(psi); A(1, 3) = std::sin(psi);
  A(2, 4) = 1.0;
  Eigen::Matrix<double, 5, 5> L = Eigen::Matrix<double, 5, 5>::Zero();
  L(3, 3) = qa;
  L(4, 4) = qw;
  Eigen::Matrix<double, 10, 10> van_loan = Eigen::Matrix<double, 10, 10>::Zero();
  van_loan.topLeftCorner<5, 5>() = -A;
  van_loan.topRightCorner<5, 5>() = L;
  van_loan.bottomRightCorner<5, 5>() = A.transpose();
  const auto exponential = (van_loan * dt).exp();
  const NativeCovariance Phi = exponential.bottomRightCorner<5, 5>().transpose();
  NativeCovariance Q = Phi * exponential.topRightCorner<5, 5>();
  Q = 0.5 * (Q + Q.transpose());
  Eigen::SelfAdjointEigenSolver<NativeCovariance> solver(Q);
  if (solver.info() != Eigen::Success || !Q.allFinite() ||
      solver.eigenvalues().minCoeff() < -kPsdTol * (1.0 + Q.norm())) return zero;
  return Q;
}

FastLioCovarianceResult AdaptiveOdomFilter::convert_fastlio_covariance(
  const Eigen::Matrix<double, 6, 6> &raw, const Eigen::Vector3d &rpy)
{
  FastLioCovarianceResult result;
  if (!raw.allFinite() || !rpy.allFinite()) {
    result.reason_code = "nonfinite";
    result.reason = "nonfinite_covariance_or_rpy";
    return result;
  }
  result.symmetry_error = (raw - raw.transpose()).norm();
  if (raw.norm() <= 1.0e-15) {
    result.reason_code = "zero";
    result.reason = "zero_covariance";
    return result;
  }
  if (result.symmetry_error > kSymTol * (1.0 + raw.norm())) {
    result.reason_code = "asymmetric";
    result.reason = "materially_asymmetric";
    return result;
  }
  const Eigen::Matrix<double, 6, 6> input_symmetric = 0.5 * (raw + raw.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> raw_solver(input_symmetric);
  if (raw_solver.info() != Eigen::Success || !raw_solver.eigenvalues().allFinite()) {
    result.reason_code = "eigendecomposition";
    result.reason = "eigendecomposition_failed";
    return result;
  }
  result.raw_minimum_eigenvalue = raw_solver.eigenvalues().minCoeff();
  if (result.raw_minimum_eigenvalue < -kPsdTol * (1.0 + raw.norm())) {
    result.reason_code = "indefinite";
    result.reason = "indefinite_covariance";
    return result;
  }

  result.conversion_jacobian.setZero();
  result.conversion_jacobian(0, 0) = 1.0;
  result.conversion_jacobian(1, 1) = 1.0;
  const Eigen::Matrix3d rotation = rpy_rotation(rpy);
  const double denominator = rotation(0, 0) * rotation(0, 0) + rotation(1, 0) * rotation(1, 0);
  if (!(denominator > 1.0e-14)) {
    result.reason_code = "yaw_singularity";
    result.reason = "euler_yaw_singularity";
    return result;
  }
  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Matrix3d generator = Eigen::Matrix3d::Zero();
    if (axis == 0) { generator(1, 2) = -1.0; generator(2, 1) = 1.0; }
    if (axis == 1) { generator(0, 2) = 1.0; generator(2, 0) = -1.0; }
    if (axis == 2) { generator(0, 1) = -1.0; generator(1, 0) = 1.0; }
    const Eigen::Matrix3d d_rotation = rotation * generator;
    result.conversion_jacobian(2, 3 + axis) =
      (rotation(0, 0) * d_rotation(1, 0) - rotation(1, 0) * d_rotation(0, 0)) / denominator;
  }
  result.planar_raw = result.conversion_jacobian * input_symmetric * result.conversion_jacobian.transpose();
  result.planar = 0.5 * (result.planar_raw + result.planar_raw.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> planar_solver(result.planar);
  if (planar_solver.info() != Eigen::Success || !planar_solver.eigenvalues().allFinite()) {
    result.reason_code = "converted_eigendecomposition";
    result.reason = "converted_eigendecomposition_failed";
    return result;
  }
  result.converted_minimum_eigenvalue = planar_solver.eigenvalues().minCoeff();
  if (result.converted_minimum_eigenvalue < -kPsdTol * (1.0 + result.planar.norm())) {
    result.reason_code = "converted_indefinite";
    result.reason = "converted_indefinite_covariance";
    return result;
  }
  result.status = CovarianceStatus::valid;
  result.reason_code = "valid";
  result.reason = "valid_right_tangent_to_planar_yaw";
  return result;
}

UpdateResult AdaptiveOdomFilter::validated_linear_update(
  const NativeState &prior, const NativeCovariance &prior_covariance,
  const Eigen::VectorXd &z, const Eigen::VectorXd &h, const Eigen::MatrixXd &H,
  const Eigen::MatrixXd &R_input, SourceKind source, double threshold, bool gate, double covariance_floor)
{
  UpdateResult result;
  result.posterior = prior;
  result.posterior_covariance = prior_covariance;
  result.threshold = threshold;
  if (prior_covariance.rows() != 5 || prior_covariance.cols() != 5 ||
      H.cols() != 5 || H.rows() != z.size() || h.size() != z.size() ||
      R_input.rows() != z.size() || R_input.cols() != z.size() ||
      z.size() == 0 || !prior.allFinite() || !prior_covariance.allFinite() ||
      !z.allFinite() || !h.allFinite() || !H.allFinite() || !R_input.allFinite()) {
    result.decision = UpdateDecision::invalid;
    result.reason = "dimension_or_nonfinite_input";
    return result;
  }

  Eigen::MatrixXd P, R;
  if (!validate_psd(prior_covariance, P, 0.0)) {
    result.decision = UpdateDecision::invalid;
    result.reason = "invalid_prior_covariance";
    return result;
  }
  if (!validate_psd(R_input, R, covariance_floor)) {
    result.decision = UpdateDecision::invalid;
    result.reason = "invalid_measurement_covariance";
    return result;
  }
  result.R = R;
  result.innovation = z - h;
  if ((source == SourceKind::lidar || source == SourceKind::visual) && result.innovation.size() >= 3) {
    result.innovation(2) = wrap_angle(result.innovation(2));
  } else if (source == SourceKind::imu && result.innovation.size() == 1) {
    result.innovation(0) = wrap_angle(result.innovation(0));
  }

  // Canonical innovation covariance: form first, symmetrize second.
  result.S_raw = H * P * H.transpose() + R;
  result.S = 0.5 * (result.S_raw + result.S_raw.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> S_solver(result.S);
  if (S_solver.info() != Eigen::Success || !result.S.allFinite() || !S_solver.eigenvalues().allFinite()) {
    result.decision = UpdateDecision::failed;
    result.reason = "innovation_eigendecomposition_failed";
    return result;
  }
  const double minimum = S_solver.eigenvalues().minCoeff();
  const double maximum = S_solver.eigenvalues().maxCoeff();
  result.minimum_eigenvalue = minimum;
  result.condition_number = maximum / minimum;
  if (!(minimum > kSMin) || !std::isfinite(result.condition_number) || result.condition_number > kConditionLimit) {
    result.decision = UpdateDecision::failed;
    result.reason = "innovation_not_spd_or_ill_conditioned";
    return result;
  }

  Eigen::LDLT<Eigen::MatrixXd> decomposition(result.S);
  if (decomposition.info() != Eigen::Success || !decomposition.isPositive()) {
    result.decision = UpdateDecision::failed;
    result.reason = "innovation_solve_failed";
    return result;
  }
  result.K = decomposition.solve(H * P).transpose();
  const Eigen::VectorXd solved_innovation = decomposition.solve(result.innovation);
  result.nis = result.innovation.dot(solved_innovation);
  if (!result.K.allFinite() || !std::isfinite(result.nis) || result.nis < 0.0) {
    result.decision = UpdateDecision::failed;
    result.reason = "nonfinite_solution";
    return result;
  }
  if (gate && std::isfinite(threshold) && result.nis > threshold) {
    result.decision = UpdateDecision::rejected;
    result.reason = "innovation_gate";
    result.correction = Eigen::VectorXd::Zero(5);
    return result;
  }

  result.posterior = prior + result.K * result.innovation;
  result.posterior(static_cast<int>(StateIndex::yaw)) = wrap_angle(result.posterior(static_cast<int>(StateIndex::yaw)));
  const NativeCovariance identity = NativeCovariance::Identity();
  const NativeCovariance A = identity - result.K * H;
  result.posterior_covariance = A * P * A.transpose() + result.K * R * result.K.transpose();
  result.posterior_covariance = 0.5 * (result.posterior_covariance + result.posterior_covariance.transpose());
  Eigen::SelfAdjointEigenSolver<NativeCovariance> posterior_solver(result.posterior_covariance);
  if (!result.posterior.allFinite() || posterior_solver.info() != Eigen::Success ||
      !posterior_solver.eigenvalues().allFinite() ||
      posterior_solver.eigenvalues().minCoeff() < -kPsdTol * (1.0 + result.posterior_covariance.norm())) {
    result.posterior = prior;
    result.posterior_covariance = prior_covariance;
    result.decision = UpdateDecision::failed;
    result.reason = "posterior_not_psd";
    return result;
  }
  result.correction = result.posterior - prior;
  result.success = true;
  result.decision = UpdateDecision::processed;
  result.reason = "accepted";
  return result;
}

AdaptiveOdomFilter::AdaptiveOdomFilter()
{
  last_source_stamp_ns_.fill(0);
  have_source_stamp_.fill(false);
  imu_gyro_history_.configure(0.25, 4096);
}

AdaptiveOdomFilter::~AdaptiveOdomFilter()
{
  stop();
}

bool AdaptiveOdomFilter::pending_less(const PendingMeasurement &a, const PendingMeasurement &b)
{
  if (a.timestamp_ns != b.timestamp_ns) return a.timestamp_ns < b.timestamp_ns;
  if (a.source != b.source) return static_cast<int>(a.source) < static_cast<int>(b.source);
  return a.assigned_event_sequence < b.assigned_event_sequence;
}

NativeState AdaptiveOdomFilter::projected_to_native(const Eigen::VectorXd &state)
{
  NativeState native = NativeState::Zero();
  if (state.size() >= 12) {
    native << state(0), state(1), state(5), state(6), state(11);
  } else if (state.size() == 5) {
    native = state;
  }
  return native;
}

NativeCovariance AdaptiveOdomFilter::projected_covariance_to_native(const Eigen::MatrixXd &covariance)
{
  NativeCovariance native = NativeCovariance::Identity() * 0.1;
  if (covariance.rows() >= 12 && covariance.cols() >= 12) {
    const int indices[5] = {0, 1, 5, 6, 11};
    for (int i = 0; i < 5; ++i) for (int j = 0; j < 5; ++j) native(i, j) = covariance(indices[i], indices[j]);
  } else if (covariance.rows() == 5 && covariance.cols() == 5) {
    native = covariance;
  }
  return native;
}

Eigen::VectorXd AdaptiveOdomFilter::expand_state(const NativeState &state)
{
  Eigen::VectorXd projected = Eigen::VectorXd::Zero(12);
  projected(0) = state(0); projected(1) = state(1); projected(5) = state(2);
  projected(6) = state(3); projected(11) = state(4);
  return projected;
}

Eigen::MatrixXd AdaptiveOdomFilter::expand_covariance(const NativeCovariance &covariance)
{
  Eigen::MatrixXd projected = Eigen::MatrixXd::Zero(12, 12);
  const int indices[5] = {0, 1, 5, 6, 11};
  for (int i = 0; i < 5; ++i) for (int j = 0; j < 5; ++j) projected(indices[i], indices[j]) = covariance(i, j);
  for (const int i : {2, 3, 4, 7, 8, 9, 10}) projected(i, i) = 1.0e6;
  return projected;
}

std::string AdaptiveOdomFilter::source_classification(UpdateDecision decision)
{
  switch (decision) {
    case UpdateDecision::initialized:
    case UpdateDecision::processed: return "fused";
    case UpdateDecision::robust: return "robust_primary";
    case UpdateDecision::source_anchored:
    case UpdateDecision::recovered: return "source_anchored";
    case UpdateDecision::prediction_only:
    case UpdateDecision::rejected: return "prediction_only";
    default: return "invalid";
  }
}

bool AdaptiveOdomFilter::valid_native_covariance(const NativeCovariance &covariance, double floor)
{
  Eigen::MatrixXd output;
  return validate_psd(covariance, output, floor);
}

void AdaptiveOdomFilter::increment_counter(std::uint64_t FilterCounters::*member, std::uint64_t amount)
{
  std::lock_guard<std::mutex> lock(counter_mutex_);
  counters_.*member += amount;
}

FilterCounters AdaptiveOdomFilter::counters() const
{
  std::lock_guard<std::mutex> lock(counter_mutex_);
  return counters_;
}

bool AdaptiveOdomFilter::prediction_stage(double dt, std::string &reason)
{
  if (!(dt > 0.0) || !std::isfinite(dt)) {
    reason = "nonpositive_or_nonfinite_event_dt";
    return true;
  }
  const NativeState prior = x_;
  const NativeCovariance F = ctrv_jacobian(prior, dt);
  const NativeCovariance Q = process_noise_covariance(prior, dt, processAccelNoiseDensity, processAngularAccelNoiseDensity);
  NativeCovariance predicted_P = F * P_ * F.transpose() + Q;
  predicted_P = 0.5 * (predicted_P + predicted_P.transpose());
  Eigen::SelfAdjointEigenSolver<NativeCovariance> solver(predicted_P);
  const NativeState predicted_x = ctrv_transition(prior, dt);
  if (!predicted_x.allFinite() || !predicted_P.allFinite() || solver.info() != Eigen::Success ||
      !solver.eigenvalues().allFinite() || solver.eigenvalues().minCoeff() < -kPsdTol * (1.0 + predicted_P.norm())) {
    reason = "prediction_state_or_covariance_invalid";
    lifecycle_.store(LifecycleState::failed);
    execution_.store(ExecutionState::failed);
    return false;
  }
  x_ = predicted_x;
  P_ = predicted_P;
  reason = "prediction_applied";
  return true;
}

void AdaptiveOdomFilter::initialize_from_lidar(
  const PendingMeasurement &measurement, const Eigen::Vector3d &z, const Eigen::Matrix3d &R,
  bool covariance_usable, double event_dt, double source_dt)
{
  const NativeState prior = x_;
  const NativeCovariance prior_covariance = P_;
  x_ = NativeState::Zero();
  x_(0) = z(0); x_(1) = z(1); x_(2) = wrap_angle(z(2));
  P_ = NativeCovariance::Zero();
  P_.block<3, 3>(0, 0) = covariance_usable ? R : Eigen::Matrix3d::Identity() * sourceAnchorInvalidCovariance;
  P_(3, 3) = initialVelocityVariance;
  P_(4, 4) = initialYawRateVariance;
  have_lidar_pose_ = true;
  lifecycle_.store(LifecycleState::initialized);
  primary_conflict_streak_ = 0;
  wheel_quarantined_ = false;

  UpdateResult result;
  result.success = true;
  result.state_valid = true;
  result.decision = UpdateDecision::initialized;
  result.reason = covariance_usable ? "first_valid_fastlio_pose" : "first_pose_source_anchor_invalid_covariance";
  result.source_validity_reason = measurement.covariance_reason;
  result.posterior = x_;
  result.posterior_covariance = P_;
  result.R = P_.block<3, 3>(0, 0);
  result.S = result.R;
  result.S_raw = result.R;
  result.K = Eigen::MatrixXd::Zero(5, 3);
  result.innovation = z - prior.head<3>();
  result.correction = x_ - prior;
  const Eigen::Matrix<double, 3, 5> H = (Eigen::Matrix<double, 3, 5>() <<
    1.0,0.0,0.0,0.0,0.0,
    0.0,1.0,0.0,0.0,0.0,
    0.0,0.0,1.0,0.0,0.0).finished();
  write_diagnostic_update(measurement, result, prior, prior_covariance, z, prior.head<3>(), H, event_dt, source_dt, "initialization");
  last_decision_ = result.decision;
  last_reason_ = result.reason;
  last_classification_ = "source_anchored";
}

bool AdaptiveOdomFilter::direct_pose_update(const PendingMeasurement &measurement, double event_dt, double source_dt)
{
  const NativeState prior = x_;
  const NativeCovariance prior_covariance = P_;
  Eigen::Vector3d z = Eigen::Vector3d::Zero();
  Eigen::Vector3d h{prior(0), prior(1), prior(2)};
  const Eigen::Matrix<double, 3, 5> H = (Eigen::Matrix<double, 3, 5>() <<
    1.0,0.0,0.0,0.0,0.0,
    0.0,1.0,0.0,0.0,0.0,
    0.0,0.0,1.0,0.0,0.0).finished();
  UpdateResult invalid;
  invalid.posterior = prior;
  invalid.posterior_covariance = prior_covariance;
  invalid.decision = UpdateDecision::invalid;
  invalid.state_valid = state_valid();

  if (measurement.measurement.size() < 6 || !measurement.measurement.head(6).allFinite()) {
    invalid.reason = "nonfinite_lidar_pose";
    write_diagnostic_update(measurement, invalid, prior, prior_covariance, z, h, H, event_dt, source_dt);
    last_decision_ = invalid.decision; last_reason_ = invalid.reason; last_classification_ = "invalid";
    return false;
  }
  z << measurement.measurement(0), measurement.measurement(1), measurement.measurement(5);

  Eigen::Matrix3d R = Eigen::Matrix3d::Identity() * lidarMissingCovariance;
  bool covariance_usable = false;
  if (measurement.covariance_status == CovarianceStatus::valid) {
    if (measurement.covariance.rows() != 6 || measurement.covariance.cols() != 6) {
      invalid.reason = "covariance_dimension";
    } else {
      const auto converted = convert_fastlio_covariance(measurement.covariance, measurement.measurement.segment<3>(3));
      R = converted.planar * lidarPoseScale;
      covariance_usable = converted.status == CovarianceStatus::valid && R.allFinite();
      if (!covariance_usable) {
        invalid.reason = converted.reason;
        invalid.source_validity_reason = converted.reason;
      }
    }
  } else if (measurement.covariance_status == CovarianceStatus::missing) {
    R = Eigen::Matrix3d::Identity() * lidarMissingCovariance;
    covariance_usable = true;
  } else {
    invalid.reason = measurement.covariance_reason.empty() ? "invalid_supplied_covariance" : measurement.covariance_reason;
    invalid.source_validity_reason = invalid.reason;
    covariance_usable = false;
  }
  if (!R.allFinite() || (covariance_usable && !valid_native_covariance((NativeCovariance() <<
      R(0,0),R(0,1),R(0,2),0,0,
      R(1,0),R(1,1),R(1,2),0,0,
      R(2,0),R(2,1),R(2,2),0,0,
      0,0,0,1,0,
      0,0,0,0,1).finished(), 0.0))) {
    covariance_usable = false;
    invalid.reason = "nonfinite_or_invalid_converted_covariance";
  }

  const bool source_anchor_allowed = sourceAnchoredMode;
  if (!have_lidar_pose_) {
    if (!covariance_usable && !source_anchor_allowed) {
      invalid.innovation = z - h;
      write_diagnostic_update(measurement, invalid, prior, prior_covariance, z, h, H, event_dt, source_dt);
      last_decision_ = invalid.decision; last_reason_ = invalid.reason; last_classification_ = "invalid";
      return false;
    }
    initialize_from_lidar(measurement, z, R, covariance_usable, event_dt, source_dt);
    return true;
  }

  if (source_anchor_allowed) {
    x_ = prior;
    x_(0) = z(0); x_(1) = z(1); x_(2) = wrap_angle(z(2));
    if (covariance_usable) {
      P_ = prior_covariance;
      P_.block<3, 5>(0, 0).setZero();
      P_.block<5, 3>(0, 0).setZero();
      P_.block<3, 3>(0, 0) = R;
    } else {
      // Pose anchoring remains exact, but invalid supplied covariance never becomes
      // a fabricated high-confidence statistical covariance.
      P_ = prior_covariance;
    }
    UpdateResult result;
    result.success = true; result.state_valid = true; result.decision = UpdateDecision::source_anchored;
    result.reason = covariance_usable ? "explicit_source_anchor" : "explicit_source_anchor_invalid_covariance";
    result.source_validity_reason = measurement.covariance_reason;
    result.posterior = x_; result.posterior_covariance = P_; result.R = P_.block<3,3>(0,0);
    result.S = result.R; result.S_raw = result.R; result.innovation = z - h;
    result.K = Eigen::MatrixXd::Zero(5,3); result.correction = x_ - prior;
    write_diagnostic_update(measurement, result, prior, prior_covariance, z, h, H, event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "source_anchored";
    primary_conflict_streak_ = 0; wheel_quarantined_ = false;
    return true;
  }

  if (!covariance_usable) {
    invalid.innovation = z - h;
    write_diagnostic_update(measurement, invalid, prior, prior_covariance, z, h, H, event_dt, source_dt);
    last_decision_ = invalid.decision; last_reason_ = invalid.reason; last_classification_ = "invalid";
    return false;
  }

  UpdateResult result = validated_linear_update(prior, prior_covariance, z, h, H, R,
                                                 SourceKind::lidar, lidarInnovationGate, true,
                                                 lidarCovarianceFloor);
  if (result.success) {
    x_ = result.posterior; P_ = result.posterior_covariance;
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "fused";
    primary_conflict_streak_ = 0; wheel_quarantined_ = false;
    write_diagnostic_update(measurement, result, prior, prior_covariance, z, h, H, event_dt, source_dt);
    return true;
  }

  if (result.decision == UpdateDecision::rejected) {
    ++primary_conflict_streak_;
    const double inflation = std::min(primaryRobustMaxInflation,
      std::max(1.0, result.nis / std::max(lidarInnovationGate, 1.0e-12)));
    UpdateResult robust = validated_linear_update(prior, prior_covariance, z, h, H, R * inflation,
                                                   SourceKind::lidar, lidarInnovationGate, true,
                                                   lidarCovarianceFloor);
    robust.robust_weight = 1.0 / inflation;
    if (robust.success) {
      x_ = robust.posterior; P_ = robust.posterior_covariance;
      robust.decision = UpdateDecision::robust;
      robust.reason = "primary_conflict_covariance_inflated";
      robust.recovery_action = primary_conflict_streak_ >= primaryRecoveryRejectStreak
        ? "wheel_quarantine_after_primary_conflict" : "none";
      if (primary_conflict_streak_ >= primaryRecoveryRejectStreak) {
        wheel_quarantined_ = true;
        increment_counter(&FilterCounters::quarantined);
      }
      last_decision_ = robust.decision; last_reason_ = robust.reason; last_classification_ = "robust_primary";
      write_diagnostic_update(measurement, robust, prior, prior_covariance, z, h, H, event_dt, source_dt);
      return true;
    }
    if (sourceAnchoredOnConflict && primary_conflict_streak_ >= primaryRecoveryRejectStreak) {
      x_ = prior; x_(0) = z(0); x_(1) = z(1); x_(2) = wrap_angle(z(2));
      P_ = prior_covariance;
      P_.block<3, 5>(0, 0).setZero(); P_.block<5, 3>(0, 0).setZero(); P_.block<3, 3>(0,0) = R;
      UpdateResult recovered;
      recovered.success = true; recovered.state_valid = true; recovered.decision = UpdateDecision::recovered;
      recovered.reason = "primary_watchdog_reanchor"; recovered.recovery_action = "reanchor_primary_pose";
      recovered.posterior = x_; recovered.posterior_covariance = P_; recovered.R = R; recovered.S = R;
      recovered.S_raw = R; recovered.innovation = z - h; recovered.K = Eigen::MatrixXd::Zero(5,3);
      recovered.correction = x_ - prior;
      increment_counter(&FilterCounters::recovered);
      last_decision_ = recovered.decision; last_reason_ = recovered.reason; last_classification_ = "recovered";
      write_diagnostic_update(measurement, recovered, prior, prior_covariance, z, h, H, event_dt, source_dt);
      return true;
    }
  }
  last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
  write_diagnostic_update(measurement, result, prior, prior_covariance, z, h, H, event_dt, source_dt);
  return false;
}

bool AdaptiveOdomFilter::wheel_update(const PendingMeasurement &measurement, double event_dt, double source_dt)
{
  const NativeState prior = x_;
  const NativeCovariance prior_covariance = P_;
  UpdateResult result;
  result.posterior = prior; result.posterior_covariance = prior_covariance; result.state_valid = state_valid();
  if (!have_lidar_pose_) {
    result.decision = UpdateDecision::prediction_only;
    result.reason = "wheel_before_lidar_initialization";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
    return false;
  }
  if (wheelInfiniteR) {
    result.decision = UpdateDecision::prediction_only;
    result.reason = "infinite_wheel_covariance";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
    return false;
  }
  if (wheel_quarantined_) {
    result.decision = UpdateDecision::rejected;
    result.reason = "wheel_quarantined_after_primary_conflict";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
    return false;
  }
  if (!measurement.covariance_reason.empty() && measurement.covariance_reason != "valid") {
    result.decision = UpdateDecision::invalid; result.reason = measurement.covariance_reason;
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "invalid";
    return false;
  }
  if (measurement.measurement.size() < 3 || measurement.covariance.rows() < 3 || measurement.covariance.cols() < 3 ||
      !measurement.measurement.head(3).allFinite()) {
    result.decision = UpdateDecision::invalid; result.reason = "invalid_wheel_measurement";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "invalid";
    return false;
  }
  if (!std::isfinite(wheelVxCovarianceInflation) || wheelVxCovarianceInflation <= 0.0 ||
      !std::isfinite(wheelWzCovarianceInflation) || wheelWzCovarianceInflation <= 0.0) {
    result.decision = UpdateDecision::invalid; result.reason = "invalid_wheel_covariance_inflation";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "invalid";
    return false;
  }
  std::vector<int> rows;
  if (wheelUseVx) rows.push_back(0);
  if (wheelUseWz) rows.push_back(2);
  if (rows.empty()) {
    result.decision = UpdateDecision::invalid; result.reason = "no_wheel_rows_enabled";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "invalid";
    return false;
  }

  Eigen::VectorXd z(rows.size()), h(rows.size());
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(rows.size(), 5);
  Eigen::MatrixXd R(rows.size(), rows.size());
  const auto gyro = imu_gyro_history_.latest_not_later_than(measurement.timestamp_ns, gyroMaxAgeSec);
  const double gyro_wz = gyro ? gyro->wz : measurement.omegaz_imu;
  const double disagreement = std::isfinite(gyro_wz) ? std::abs(measurement.measurement(2) - gyro_wz) : 0.0;
  for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
    const int source_row = rows[i];
    if (source_row == 0) {
      z(i) = measurement.measurement(0) * wheelVxScale;
      h(i) = prior(static_cast<int>(StateIndex::v));
      H(i, static_cast<int>(StateIndex::v)) = 1.0;
    } else {
      z(i) = measurement.measurement(2);
      h(i) = prior(static_cast<int>(StateIndex::wz));
      H(i, static_cast<int>(StateIndex::wz)) = 1.0;
    }
    for (int j = 0; j < static_cast<int>(rows.size()); ++j) R(i, j) = measurement.covariance(source_row, rows[j]);
  }
  /* Congruence scaling preserves PSD and never changes z. */
  for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
    const double si = std::sqrt(rows[i] == 0 ? wheelVxCovarianceInflation : wheelWzCovarianceInflation);
    for (int j = 0; j < static_cast<int>(rows.size()); ++j) {
      const double sj = std::sqrt(rows[j] == 0 ? wheelVxCovarianceInflation : wheelWzCovarianceInflation);
      R(i, j) *= si * sj;
    }
  }
  if (gamma_vx > 0.0 || gamma_omegaz > 0.0) {
    for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
      const double gamma = rows[i] == 0 ? gamma_vx : gamma_omegaz;
      const double added = std::clamp(gamma * std::max(0.0, disagreement - adaptiveDisagreementThreshold), 0.0, adaptiveMaxVariance);
      R(i, i) += added;
    }
  }
  result = validated_linear_update(prior, prior_covariance, z, h, H, R, SourceKind::wheel, wheelInnovationGate, true, wheelCovarianceFloor);
  if (result.success) {
    x_ = result.posterior; P_ = result.posterior_covariance;
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "fused";
  } else {
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
  }
  write_diagnostic_update(measurement, result, prior, prior_covariance, z, h, H, event_dt, source_dt);
  return result.success;
}

bool AdaptiveOdomFilter::attitude_update(const PendingMeasurement &measurement, double event_dt, double source_dt)
{
  const NativeState prior = x_;
  const NativeCovariance prior_covariance = P_;
  UpdateResult result;
  result.posterior = prior; result.posterior_covariance = prior_covariance;
  if (!have_lidar_pose_) {
    result.decision = UpdateDecision::prediction_only; result.reason = "imu_before_lidar_initialization";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
    return false;
  }
  if (measurement.measurement.size() < 9 || measurement.covariance.rows() < 9 || measurement.covariance.cols() < 9 ||
      !measurement.measurement.allFinite()) {
    result.decision = UpdateDecision::invalid; result.reason = "invalid_imu_attitude";
    write_diagnostic_update(measurement, result, prior, prior_covariance, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "invalid";
    return false;
  }
  Eigen::VectorXd z(1), h(1); z(0) = measurement.measurement(8); h(0) = prior(2);
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 5); H(0, 2) = 1.0;
  Eigen::MatrixXd R(1, 1); R(0, 0) = measurement.covariance(8, 8);
  result = validated_linear_update(prior, prior_covariance, z, h, H, R, SourceKind::imu, 3.841459, true, 0.0);
  if (result.success) { x_ = result.posterior; P_ = result.posterior_covariance; last_classification_ = "fused"; }
  else { last_classification_ = "prediction_only"; }
  last_decision_ = result.decision; last_reason_ = result.reason;
  write_diagnostic_update(measurement, result, prior, prior_covariance, z, h, H, event_dt, source_dt);
  return result.success;
}

void AdaptiveOdomFilter::emit_diagnostic(const std::string &record)
{
  std::lock_guard<std::mutex> lock(diagnostic_mutex_);
  if (!diagnostics_enabled_ || !diagnostic_stream_.is_open()) return;
  diagnostic_stream_ << record << '\n';
  diagnostic_stream_.flush();
  if (!diagnostic_stream_) {
    increment_counter(&FilterCounters::writer_overflow);
    execution_.store(ExecutionState::failed);
  }
}

AdaptiveOdomFilter::StateSnapshot AdaptiveOdomFilter::publish_posterior(const PendingMeasurement &measurement, char model)
{
  StateSnapshot snapshot;
  snapshot.native_state = x_;
  snapshot.native_covariance = P_;
  snapshot.state = expand_state(x_);
  snapshot.covariance = expand_covariance(P_);
  snapshot.timestamp_ns = measurement.timestamp_ns;
  snapshot.timestamp = static_cast<double>(measurement.timestamp_ns) * 1.0e-9;
  snapshot.sequence = ++next_snapshot_sequence_;
  snapshot.event_sequence = measurement.assigned_event_sequence;
  snapshot.result_sequence = last_result_sequence_;
  snapshot.adapter_sequence = measurement.adapter_sequence;
  snapshot.source_sequence = measurement.source_sequence;
  snapshot.producer_id = measurement.producer_id;
  snapshot.source = measurement.source;
  snapshot.update_model = model;
  snapshot.decision = last_decision_;
  snapshot.reason = last_reason_;
  snapshot.classification = last_classification_;
  snapshot.lifecycle = lifecycle_.load();
  snapshot.state_valid = have_lidar_pose_ && snapshot.lifecycle != LifecycleState::failed;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    ready_snapshots_.push_back(snapshot);
    published_x_ = x_;
    published_P_ = P_;
  }
  last_update_stamp_ns_.store(measurement.timestamp_ns);
  increment_counter(&FilterCounters::state_result_emitted);
  increment_counter(&FilterCounters::snapshots_produced);

  std::ostringstream out;
  out << "{\"schema_version\":\"v2.3\",\"record_type\":\"state_result\",\"state_result_id\":"
      << snapshot.sequence << ",\"result_id\":" << snapshot.result_sequence << ",\"event_sequence\":"
      << snapshot.event_sequence << ",\"adapter_sequence\":" << snapshot.adapter_sequence
      << ",\"source_sequence\":"; json_optional_u64(out, snapshot.source_sequence);
  out << ",\"producer_id\":"; json_string(out, snapshot.producer_id);
  out << ",\"timestamp_ns\":" << snapshot.timestamp_ns << ",\"timestamp_s\":";
  json_num(out, snapshot.timestamp);
  out << ",\"source\":"; json_string(out, source_name(snapshot.source));
  out << ",\"decision\":"; json_string(out, decision_name(snapshot.decision));
  out << ",\"reason\":"; json_string(out, snapshot.reason);
  out << ",\"state_valid\":" << (snapshot.state_valid ? "true" : "false")
      << ",\"lifecycle\":"; json_string(out, lifecycle_name(snapshot.lifecycle));
  out << ",\"execution\":"; json_string(out, execution_name(execution_.load()));
  out << ",\"native_state_dim\":5,\"native_covariance_shape\":[5,5],\"native_state\":";
  json_vector(out, snapshot.native_state);
  out << ",\"native_covariance\":"; json_matrix(out, snapshot.native_covariance);
  out << ",\"configuration_hash\":"; json_string(out, diagnostics_configuration_hash_); out << '}';
  emit_diagnostic(out.str());
  return snapshot;
}


void AdaptiveOdomFilter::write_canonical_input_event(
  const PendingMeasurement &measurement, const char *record_type)
{
  CanonicalEvent event = measurement;
  event.event_sequence = measurement.assigned_event_sequence;
  event.adapter_sequence = measurement.adapter_sequence;
  const std::string encoded = serialize_canonical_event(event);
  std::ostringstream out;
  out << "{\"schema_version\":\"v2.4\",\"record_type\":";
  json_string(out, record_type);
  out << ",\"event_sequence\":" << measurement.assigned_event_sequence
      << ",\"adapter_sequence\":" << measurement.adapter_sequence
      << ",\"source_sequence\":";
  json_optional_u64(out, measurement.source_sequence);
  out << ",\"producer_id\":";
  json_string(out, measurement.producer_id);
  out << ",\"timestamp_ns\":" << measurement.timestamp_ns
      << ",\"canonical_event_sha256\":";
  json_string(out, sha256_hex(encoded));
  out << ",\"canonical_event\":";
  json_string(out, encoded);
  out << ",\"merger_policy\":\"per_channel_watermark_bounded_lateness\"}";
  emit_diagnostic(out.str());
}

void AdaptiveOdomFilter::write_diagnostic_event(const PendingMeasurement &measurement, const char *decision, double event_dt, double source_dt, const char *record_type)
{
  std::ostringstream out;
  out << "{\"schema_version\":\"v2.3\",\"record_type\":"; json_string(out, record_type); out << ",\"event_sequence\":"
      << measurement.assigned_event_sequence << ",\"adapter_sequence\":" << measurement.adapter_sequence
      << ",\"source_sequence\":"; json_optional_u64(out, measurement.source_sequence);
  out << ",\"producer_id\":"; json_string(out, measurement.producer_id);
  out << ",\"source\":"; json_string(out, source_name(measurement.source));
  out << ",\"timestamp_ns\":" << measurement.timestamp_ns << ",\"decision\":"; json_string(out, decision);
  out << ",\"event_dt\":"; json_num(out, event_dt); out << ",\"source_dt\":"; json_num(out, source_dt);
  out << ",\"configuration_hash\":"; json_string(out, diagnostics_configuration_hash_); out << '}';
  emit_diagnostic(out.str());
}

void AdaptiveOdomFilter::write_diagnostic_update(
  const PendingMeasurement &measurement, const UpdateResult &result, const Eigen::VectorXd &prior,
  const Eigen::MatrixXd &prior_covariance, const Eigen::VectorXd &z, const Eigen::VectorXd &h,
  const Eigen::MatrixXd &H, double event_dt, double source_dt, const char *record_type)
{
  last_result_sequence_ = ++next_result_sequence_;
  std::ostringstream out;
  out << "{\"schema_version\":\"v2.3\",\"record_type\":"; json_string(out, record_type);
  out << ",\"result_id\":" << last_result_sequence_ << ",\"event_sequence\":" << measurement.assigned_event_sequence
      << ",\"adapter_sequence\":" << measurement.adapter_sequence << ",\"source_sequence\":";
  json_optional_u64(out, measurement.source_sequence);
  out << ",\"producer_id\":"; json_string(out, measurement.producer_id);
  out << ",\"source\":"; json_string(out, source_name(measurement.source));
  out << ",\"timestamp_ns\":" << measurement.timestamp_ns << ",\"decision\":"; json_string(out, decision_name(result.decision));
  out << ",\"reason\":"; json_string(out, result.reason);
  out << ",\"source_validity_reason\":"; json_string(out, result.source_validity_reason.empty() ? measurement.covariance_reason : result.source_validity_reason);
  out << ",\"native_state_dim\":5,\"native_covariance_shape\":[5,5],\"measurement_dim\":" << z.size();
  out << ",\"prior_state\":"; json_vector(out, prior); out << ",\"posterior_state\":"; json_vector(out, result.posterior);
  out << ",\"prior_covariance\":"; json_matrix(out, prior_covariance); out << ",\"posterior_covariance\":";
  json_matrix(out, result.posterior_covariance);
  out << ",\"z\":"; json_vector(out, z); out << ",\"h_x\":"; json_vector(out, h);
  out << ",\"innovation\":"; json_vector(out, result.innovation); out << ",\"H\":"; json_matrix(out, H);
  out << ",\"R\":"; json_matrix(out, result.R); out << ",\"S_raw\":"; json_matrix(out, result.S_raw);
  out << ",\"S\":"; json_matrix(out, result.S); out << ",\"K\":"; json_matrix(out, result.K);
  out << ",\"correction\":"; json_vector(out, result.correction);
  out << ",\"nis\":"; json_num(out, result.nis); out << ",\"gate_threshold\":"; json_num(out, result.threshold);
  out << ",\"robust_weight\":"; json_num(out, result.robust_weight);
  out << ",\"innovation_condition_number\":"; json_num(out, result.condition_number);
  out << ",\"innovation_minimum_eigenvalue\":"; json_num(out, result.minimum_eigenvalue);
  out << ",\"regularization_action\":"; json_string(out, result.regularization_action);
  out << ",\"recovery_action\":"; json_string(out, result.recovery_action);
  out << ",\"event_dt\":"; json_num(out, event_dt); out << ",\"source_dt\":"; json_num(out, source_dt);
  out << ",\"configuration_hash\":"; json_string(out, diagnostics_configuration_hash_); out << '}';
  emit_diagnostic(out.str());
}

void AdaptiveOdomFilter::write_terminal_record(const std::string &reason)
{
  bool expected = false;
  if (!terminal_written_.compare_exchange_strong(expected, true)) return;
  const FilterCounters count = counters();
  const bool identities = count.adapter_received == count.adapter_accepted + count.adapter_rejected &&
                        count.enqueued == count.processed && count.state_result_emitted == count.snapshots_produced &&
                        count.snapshots_published == count.publish_succeeded &&
                        count.result_drained == count.state_result_emitted &&
                        count.publish_succeeded + count.publish_failed == count.result_drained;
  const bool complete = identities && count.writer_overflow == 0;
  std::ostringstream out;
  out << "{\"schema_version\":\"v2.3\",\"record_type\":\"terminal\",\"complete\":" << (complete ? "true" : "false") << ",\"close_reason\":";
  json_string(out, reason);
  out << ",\"terminal_counter_identities\":" << (identities ? "true" : "false");
  out << ",\"execution\":"; json_string(out, execution_name(execution_.load()));
  out << ",\"adapter_received\":" << count.adapter_received << ",\"adapter_rejected\":" << count.adapter_rejected
      << ",\"adapter_accepted\":" << count.adapter_accepted << ",\"enqueued\":" << count.enqueued
      << ",\"terminally_rejected\":" << count.terminally_rejected << ",\"processed\":" << count.processed
      << ",\"update_attempted\":" << count.update_attempted << ",\"update_accepted\":" << count.update_accepted
      << ",\"update_rejected\":" << count.update_rejected << ",\"state_result_emitted\":" << count.state_result_emitted
      << ",\"result_drained\":" << count.result_drained << ",\"publish_succeeded\":" << count.publish_succeeded
      << ",\"publish_failed\":" << count.publish_failed
      << ",\"received\":" << count.received << ",\"validated\":" << count.validated
      << ",\"invalid\":" << count.invalid << ",\"rejected\":" << count.rejected
      << ",\"initialized\":" << count.initialized << ",\"anchored\":" << count.anchored
      << ",\"recovered\":" << count.recovered << ",\"quarantined\":" << count.quarantined
      << ",\"failed\":" << count.failed << ",\"snapshots_produced\":" << count.snapshots_produced
      << ",\"snapshots_published\":" << count.snapshots_published << ",\"duplicate_rejected\":" << count.duplicate_rejected
      << ",\"stale_rejected\":" << count.stale_rejected << ",\"writer_backlog\":" << count.writer_backlog
      << ",\"writer_overflow\":" << count.writer_overflow
      << ",\"merger_late_rejected\":" << count.merger_late_rejected
      << ",\"merger_pressure_rejected\":" << count.merger_pressure_rejected
      << ",\"no_op_bypassed\":" << count.no_op_bypassed << '}';
  emit_diagnostic(out.str());
  std::lock_guard<std::mutex> lock(diagnostic_mutex_);
  if (diagnostic_stream_.is_open()) {
    diagnostic_stream_.flush();
    diagnostic_stream_.close();
  }
}


void AdaptiveOdomFilter::configure_event_merger_locked()
{
  std::vector<SourceKind> required;
  if (enableImu && (enableImuAttitudeUpdate || enableImuGyroIndicator)) required.push_back(SourceKind::imu);
  if (enableWheel) required.push_back(SourceKind::wheel);
  if (enableVisual) required.push_back(SourceKind::visual);
  if (enableLidar) required.push_back(SourceKind::lidar);
  const long double lateness = std::max(0.0, measurementReorderWindowSec) * 1.0e9L;
  const StampNs lateness_ns = lateness >= static_cast<long double>(std::numeric_limits<StampNs>::max())
    ? std::numeric_limits<StampNs>::max() : static_cast<StampNs>(std::llround(lateness));
  event_merger_.configure(required, lateness_ns, mergerQueueSize);
  merger_configured_ = true;
}

void AdaptiveOdomFilter::move_released_measurements_locked()
{
  for (CanonicalEvent event : event_merger_.release_ready()) {
    PendingMeasurement measurement;
    static_cast<CanonicalEvent &>(measurement) = std::move(event);
    measurement.assigned_event_sequence = measurement.event_sequence.value_or(0);
    write_canonical_input_event(measurement, "canonical_engine_input_event");
    pending_measurements_.push_back(std::move(measurement));
  }
}

void AdaptiveOdomFilter::enqueue_measurement(PendingMeasurement measurement)
{
  bool accepted = false;
  std::string rejection_reason;
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    if (!merger_configured_) configure_event_merger_locked();
    measurement.assigned_event_sequence = next_event_sequence_++;
    measurement.event_sequence = measurement.assigned_event_sequence;
    measurement.adapter_sequence = ++next_adapter_sequence_;
    increment_counter(&FilterCounters::adapter_received);
    increment_counter(&FilterCounters::received);
    write_canonical_input_event(measurement);
    if (!accepting_.load() || finish_requested_.load()) {
      rejection_reason = "terminally_rejected_after_finish";
      increment_counter(&FilterCounters::adapter_rejected);
      increment_counter(&FilterCounters::terminally_rejected);
    } else {
      CanonicalEvent canonical = measurement;
      if (!event_merger_.submit(std::move(canonical), rejection_reason)) {
        increment_counter(&FilterCounters::adapter_rejected);
        increment_counter(&FilterCounters::terminally_rejected);
        if (rejection_reason == "late_beyond_watermark") increment_counter(&FilterCounters::merger_late_rejected);
        if (rejection_reason == "merger_queue_pressure") increment_counter(&FilterCounters::merger_pressure_rejected);
      } else {
        increment_counter(&FilterCounters::adapter_accepted);
        increment_counter(&FilterCounters::validated);
        increment_counter(&FilterCounters::enqueued);
        move_released_measurements_locked();
        accepted = true;
      }
    }
  }
  if (accepted) {
    ingress_cv_.notify_one();
  } else {
    write_canonical_input_event(measurement, "canonical_input_rejection");
    write_diagnostic_event(measurement, rejection_reason.c_str(), 0.0, measurement.source_dt, "adapter_rejection");
  }
}

AdaptiveOdomFilter::StateSnapshot AdaptiveOdomFilter::process_measurement(
  const PendingMeasurement &measurement, bool count_ingress)
{
  (void)count_ingress;
  const auto account_and_publish = [&](char model) {
    increment_counter(&FilterCounters::processed);
    if (measurement.source != SourceKind::imu || enableImuAttitudeUpdate) {
      increment_counter(&FilterCounters::update_attempted);
      switch (last_decision_) {
        case UpdateDecision::initialized:
        case UpdateDecision::processed:
        case UpdateDecision::robust:
        case UpdateDecision::source_anchored:
        case UpdateDecision::recovered:
          increment_counter(&FilterCounters::update_accepted); break;
        case UpdateDecision::rejected:
        case UpdateDecision::invalid:
        case UpdateDecision::failed:
          increment_counter(&FilterCounters::update_rejected); break;
        case UpdateDecision::prediction_only: break;
      }
    }
    if (last_decision_ == UpdateDecision::invalid) increment_counter(&FilterCounters::invalid);
    if (last_decision_ == UpdateDecision::rejected) increment_counter(&FilterCounters::rejected);
    if (last_decision_ == UpdateDecision::failed) increment_counter(&FilterCounters::failed);
    if (last_decision_ == UpdateDecision::initialized) increment_counter(&FilterCounters::initialized);
    if (last_decision_ == UpdateDecision::source_anchored) increment_counter(&FilterCounters::anchored);
    return publish_posterior(measurement, model);
  };

  if (measurement.source == SourceKind::wheel && wheelInfiniteR) {
    // Infinite-R is an auditable observational no-op.  It must occur before
    // source history, prediction, event time, recovery, or publication state.
    write_diagnostic_event(
      measurement, "infinite_wheel_bypassed_observationally_noop", 0.0, measurement.source_dt,
      "infinite_wheel_bypass");
    increment_counter(&FilterCounters::processed);
    increment_counter(&FilterCounters::no_op_bypassed);
    StateSnapshot current;
    get_state_snapshot(current);
    return current;
  }

  if (measurement.source == SourceKind::imu && !enableImuAttitudeUpdate) {
    if (enableImuGyroIndicator && measurement.measurement.size() > 5 && std::isfinite(measurement.measurement(5))) {
      imu_gyro_history_.add(measurement.timestamp_ns, measurement.measurement(5), measurement.source_sequence.value_or(0));
    }
    write_diagnostic_event(measurement, "indicator_only", 0.0, measurement.source_dt);
    increment_counter(&FilterCounters::processed);
    StateSnapshot current;
    get_state_snapshot(current);
    return current;
  }

  const int source_index = static_cast<int>(measurement.source);
  if (have_source_stamp_[source_index] && measurement.timestamp_ns <= last_source_stamp_ns_[source_index]) {
    UpdateResult result;
    result.decision = UpdateDecision::rejected; result.reason = "duplicate_rejected";
    result.posterior = x_; result.posterior_covariance = P_; result.state_valid = state_valid();
    write_diagnostic_update(measurement, result, x_, P_, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), 0.0, measurement.source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
    increment_counter(&FilterCounters::duplicate_rejected);
    return account_and_publish(measurement.source == SourceKind::lidar ? 'l' : measurement.source == SourceKind::wheel ? 'w' : 'i');
  }
  have_source_stamp_[source_index] = true;
  last_source_stamp_ns_[source_index] = measurement.timestamp_ns;

  if (!have_lidar_pose_ && measurement.source == SourceKind::wheel) {
    UpdateResult result;
    result.decision = UpdateDecision::prediction_only; result.reason = "wheel_before_lidar_initialization";
    result.posterior = x_; result.posterior_covariance = P_; result.state_valid = false;
    write_diagnostic_update(measurement, result, x_, P_, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), 0.0, measurement.source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
    return account_and_publish('w');
  }
  if (have_event_stamp_ && measurement.timestamp_ns < last_event_stamp_ns_) {
    UpdateResult result;
    result.decision = UpdateDecision::rejected; result.reason = "backwards_time_rejected";
    result.posterior = x_; result.posterior_covariance = P_; result.state_valid = state_valid();
    write_diagnostic_update(measurement, result, x_, P_, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), 0.0, measurement.source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "prediction_only";
    increment_counter(&FilterCounters::stale_rejected);
    return account_and_publish(measurement.source == SourceKind::lidar ? 'l' : measurement.source == SourceKind::wheel ? 'w' : 'i');
  }

  const double event_dt = have_event_stamp_ ? seconds_between(measurement.timestamp_ns, last_event_stamp_ns_) : 0.0;
  std::string prediction_reason;
  if (!prediction_stage(event_dt, prediction_reason)) {
    UpdateResult result;
    result.decision = UpdateDecision::failed; result.reason = prediction_reason;
    result.posterior = x_; result.posterior_covariance = P_; result.state_valid = state_valid();
    write_diagnostic_update(measurement, result, x_, P_, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, measurement.source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "invalid";
    return account_and_publish(measurement.source == SourceKind::lidar ? 'l' : measurement.source == SourceKind::wheel ? 'w' : 'i');
  }
  last_event_stamp_ns_ = measurement.timestamp_ns;
  have_event_stamp_ = true;

  const bool disabled = (measurement.source == SourceKind::wheel && !enableWheel) ||
                        (measurement.source == SourceKind::lidar && !enableLidar) ||
                        (measurement.source == SourceKind::visual && !enableVisual);
  bool updated = false;
  if (disabled) {
    UpdateResult result;
    result.decision = UpdateDecision::invalid; result.reason = "disabled_source";
    result.posterior = x_; result.posterior_covariance = P_; result.state_valid = state_valid();
    write_diagnostic_update(measurement, result, x_, P_, Eigen::VectorXd(), Eigen::VectorXd(), Eigen::MatrixXd(), event_dt, measurement.source_dt);
    last_decision_ = result.decision; last_reason_ = result.reason; last_classification_ = "invalid";
  } else if (measurement.source == SourceKind::wheel) {
    updated = wheel_update(measurement, event_dt, measurement.source_dt);
  } else if (measurement.source == SourceKind::lidar) {
    updated = direct_pose_update(measurement, event_dt, measurement.source_dt);
  } else if (measurement.source == SourceKind::imu) {
    updated = attitude_update(measurement, event_dt, measurement.source_dt);
  } else {
    last_decision_ = UpdateDecision::invalid; last_reason_ = "visual_disabled_in_v2"; last_classification_ = "invalid";
  }
  (void)updated;
  return account_and_publish(measurement.source == SourceKind::lidar ? 'l' : measurement.source == SourceKind::wheel ? 'w' : 'i');
}


void AdaptiveOdomFilter::run()
{
  while (running_.load()) {
    PendingMeasurement measurement;
    bool have_measurement = false;
    {
      std::unique_lock<std::mutex> lock(ingress_mutex_);
      ingress_cv_.wait_for(lock, std::chrono::milliseconds(5), [this] {
        return !running_.load() || !pending_measurements_.empty();
      });
      if (!running_.load()) break;
      if (!pending_measurements_.empty()) {
        measurement = std::move(pending_measurements_.front());
        pending_measurements_.erase(pending_measurements_.begin());
        have_measurement = true;
      }
    }
    if (have_measurement) process_measurement(measurement, true);
  }
}

void AdaptiveOdomFilter::configure_diagnostics(bool enabled, const std::string &path, const std::string &hash, const std::string &effective_config)
{
  std::lock_guard<std::mutex> lock(diagnostic_mutex_);
  if (diagnostic_stream_.is_open()) diagnostic_stream_.close();
  diagnostics_enabled_ = enabled && !path.empty();
  diagnostics_path_ = path;
  diagnostics_configuration_hash_ = hash;
  if (!diagnostics_enabled_) return;
  if (std::filesystem::exists(path)) {
    throw std::runtime_error("refusing to overwrite existing diagnostic artifact: " + path);
  }
  diagnostic_stream_.open(path, std::ios::out);
  if (!diagnostic_stream_.is_open()) {
    diagnostics_enabled_ = false;
    lifecycle_.store(LifecycleState::failed);
    execution_.store(ExecutionState::failed);
    throw std::runtime_error("cannot open diagnostics path: " + path);
  }
  if (!effective_config.empty()) { std::ostringstream record; record << "{\"schema_version\":\"v2.4\",\"record_type\":\"effective_configuration\",\"configuration_sha256\":\"" << hash << "\",\"configuration_text_hex\":\"" << hex_encode(effective_config) << "\"}"; diagnostic_stream_ << record.str() << '\n'; diagnostic_stream_.flush(); }
}

AdaptiveOdomFilter::CanonicalResult AdaptiveOdomFilter::process(const CanonicalEvent &event)
{
  PendingMeasurement measurement;
  static_cast<CanonicalEvent &>(measurement) = event;
  measurement.assigned_event_sequence = event.event_sequence.value_or(next_event_sequence_++);
  measurement.event_sequence = measurement.assigned_event_sequence;
  if (event.event_sequence && *event.event_sequence >= next_event_sequence_) next_event_sequence_ = *event.event_sequence + 1;
  if (measurement.adapter_sequence == 0) measurement.adapter_sequence = ++next_adapter_sequence_;
  const std::uint64_t before = counters().state_result_emitted;
  const StateSnapshot snapshot = process_measurement(measurement, false);
  const std::uint64_t after = counters().state_result_emitted;
  return {snapshot, measurement.assigned_event_sequence, after > before};
}

void AdaptiveOdomFilter::record_adapter_rejection(
  SourceKind source, std::optional<StampNs> timestamp_ns, const std::string &reason,
  std::optional<std::uint64_t> source_sequence, const std::string &producer_id, std::optional<RawStampFields> original_stamp)
{
  PendingMeasurement measurement;
  measurement.source = source;
  measurement.timestamp_ns = timestamp_ns.value_or(0);
  measurement.source_sequence = source_sequence;
  measurement.producer_id = producer_id;
  measurement.original_stamp = original_stamp;
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    measurement.assigned_event_sequence = next_event_sequence_++;
    measurement.adapter_sequence = ++next_adapter_sequence_;
  }
  increment_counter(&FilterCounters::adapter_received);
  increment_counter(&FilterCounters::received);
  increment_counter(&FilterCounters::adapter_rejected);
  write_diagnostic_event(measurement, reason.c_str(), 0.0, 0.0, "adapter_rejection");  write_canonical_input_event(measurement, "canonical_input_rejection");
}

void AdaptiveOdomFilter::mark_publish_result(bool success)
{
  if (success) {
    increment_counter(&FilterCounters::publish_succeeded);
    increment_counter(&FilterCounters::snapshots_published);
  } else {
    increment_counter(&FilterCounters::publish_failed);
  }
}

void AdaptiveOdomFilter::finish_channel(SourceKind source)
{
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    if (!merger_configured_) configure_event_merger_locked();
    event_merger_.finish_channel(source);
    move_released_measurements_locked();
  }
  ingress_cv_.notify_all();
}

FinishSummary AdaptiveOdomFilter::finish_stream()
{
  std::lock_guard<std::mutex> finish_lock(finish_mutex_);
  if (!finish_requested_.exchange(true)) {
    {
      std::lock_guard<std::mutex> ingress_lock(ingress_mutex_);
      accepting_.store(false);
      execution_.store(ExecutionState::finishing);
      if (!merger_configured_) configure_event_merger_locked();
      for (CanonicalEvent event : event_merger_.finish_all()) {
        PendingMeasurement measurement;
        static_cast<CanonicalEvent &>(measurement) = std::move(event);
        measurement.assigned_event_sequence = measurement.event_sequence.value_or(0);
        write_canonical_input_event(measurement, "canonical_engine_input_event");
        pending_measurements_.push_back(std::move(measurement));
      }
      running_.store(false);
    }
    ingress_cv_.notify_all();
    if (worker_.joinable()) worker_.join();
    flush_pending_measurements();
    if (lifecycle_.load() != LifecycleState::failed) lifecycle_.store(LifecycleState::finished);
    if (execution_.load() != ExecutionState::failed) execution_.store(ExecutionState::finished);
  }
  const FilterCounters count = counters();
  bool pending_empty = false;
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    pending_empty = pending_measurements_.empty() && event_merger_.empty();
  }
  const bool complete = pending_empty && count.enqueued == count.processed && count.writer_overflow == 0 &&
                        count.state_result_emitted == count.snapshots_produced;
  return {complete, finish_requested_.load() ? "flush_complete" : "not_finished", count};
}

void AdaptiveOdomFilter::flush_pending_measurements()
{
  std::vector<PendingMeasurement> tail;
  {
    std::lock_guard<std::mutex> lock(ingress_mutex_);
    std::stable_sort(pending_measurements_.begin(), pending_measurements_.end(), pending_less);
    tail.swap(pending_measurements_);
  }
  for (const auto &measurement : tail) process_measurement(measurement, true);
}

FinishSummary AdaptiveOdomFilter::finalize_stream(const std::string &reason)
{
  finish_stream();
  write_terminal_record(reason);
  const FilterCounters count = counters();
  return {count.writer_overflow == 0, reason, count};
}
void AdaptiveOdomFilter::start()
{
  bool expected = false;
  if (running_.compare_exchange_strong(expected, true)) {
    execution_.store(ExecutionState::accepting);
    worker_ = std::thread(&AdaptiveOdomFilter::run, this);
  }
}

void AdaptiveOdomFilter::stop()
{
  finalize_stream("stop");
}

void AdaptiveOdomFilter::get_state(Eigen::VectorXd &state, Eigen::MatrixXd &covariance)
{
  char model{};
  get_state(state, covariance, model);
}

std::uint64_t AdaptiveOdomFilter::get_state(Eigen::VectorXd &state, Eigen::MatrixXd &covariance, char &model)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  state = expand_state(published_x_);
  covariance = expand_covariance(published_P_);
  model = last_decision_ == UpdateDecision::failed ? 'f' : 'u';
  return next_snapshot_sequence_;
}

void AdaptiveOdomFilter::get_state_snapshot(StateSnapshot &snapshot)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  snapshot.native_state = published_x_;
  snapshot.native_covariance = published_P_;
  snapshot.state = expand_state(published_x_);
  snapshot.covariance = expand_covariance(published_P_);
  snapshot.timestamp_ns = last_update_stamp_ns_.load();
  snapshot.timestamp = static_cast<double>(snapshot.timestamp_ns) * 1.0e-9;
  snapshot.sequence = next_snapshot_sequence_;
  snapshot.decision = last_decision_;
  snapshot.reason = last_reason_;
  snapshot.classification = last_classification_;
  snapshot.lifecycle = lifecycle_.load();
  snapshot.state_valid = state_valid();
}

bool AdaptiveOdomFilter::pop_state_snapshot(StateSnapshot &snapshot)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (ready_snapshots_.empty()) return false;
  snapshot = std::move(ready_snapshots_.front());
  ready_snapshots_.pop_front();
  increment_counter(&FilterCounters::result_drained);
  return true;
}

StampNs AdaptiveOdomFilter::get_last_update_stamp_ns() const { return last_update_stamp_ns_.load(); }
double AdaptiveOdomFilter::get_last_update_stamp() const { return static_cast<double>(get_last_update_stamp_ns()) * 1.0e-9; }

void AdaptiveOdomFilter::set_initial_state(Eigen::VectorXd state, Eigen::MatrixXd covariance)
{
  const NativeState native = projected_to_native(state);
  const NativeCovariance native_covariance = projected_covariance_to_native(covariance);
  if (!native.allFinite() || !valid_native_covariance(native_covariance)) {
    lifecycle_.store(LifecycleState::failed); execution_.store(ExecutionState::failed); return;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);
  x_ = native; P_ = native_covariance; published_x_ = native; published_P_ = native_covariance;
  have_lidar_pose_ = true; lifecycle_.store(LifecycleState::initialized);
}

LifecycleState AdaptiveOdomFilter::lifecycle() const { return lifecycle_.load(); }
ExecutionState AdaptiveOdomFilter::execution_state() const { return execution_.load(); }
bool AdaptiveOdomFilter::state_valid() const { return have_lidar_pose_ && lifecycle_.load() != LifecycleState::failed; }

void AdaptiveOdomFilter::correction_imu_data(
  Eigen::VectorXd measurement, Eigen::MatrixXd covariance, double dt, StampNs stamp_ns,
  std::optional<std::uint64_t> source_sequence, const std::string &producer_id)
{
  PendingMeasurement event;
  event.source = SourceKind::imu; event.timestamp_ns = stamp_ns; event.source_sequence = source_sequence;
  event.producer_id = producer_id; event.measurement = std::move(measurement); event.covariance = std::move(covariance); event.source_dt = dt;
  enqueue_measurement(std::move(event));
}

void AdaptiveOdomFilter::correction_wheel_data(
  Eigen::VectorXd measurement, Eigen::MatrixXd covariance, double dt, double gyro_wz, StampNs stamp_ns,
  std::optional<std::uint64_t> source_sequence, const std::string &covariance_reason, const std::string &producer_id)
{
  PendingMeasurement event;
  event.source = SourceKind::wheel; event.timestamp_ns = stamp_ns; event.source_sequence = source_sequence;
  event.producer_id = producer_id; event.measurement = std::move(measurement); event.covariance = std::move(covariance);
  event.source_dt = dt; event.omegaz_imu = gyro_wz; event.covariance_reason = covariance_reason;
  enqueue_measurement(std::move(event));
}

void AdaptiveOdomFilter::correction_lidar_data(
  Eigen::VectorXd measurement, Eigen::MatrixXd covariance, double dt, double corner, double surf, bool covariance_is_twist,
  StampNs stamp_ns, CovarianceStatus covariance_status, const std::string &covariance_reason,
  std::optional<std::uint64_t> source_sequence, const std::string &producer_id)
{
  PendingMeasurement event;
  event.source = SourceKind::lidar; event.timestamp_ns = stamp_ns; event.source_sequence = source_sequence;
  event.producer_id = producer_id; event.measurement = std::move(measurement); event.covariance = std::move(covariance);
  event.source_dt = dt; event.corner = corner; event.surf = surf; event.covariance_is_twist = covariance_is_twist;
  event.covariance_status = covariance_status; event.covariance_reason = covariance_reason;
  enqueue_measurement(std::move(event));
}

void AdaptiveOdomFilter::correction_visual_data(
  Eigen::VectorXd measurement, Eigen::MatrixXd covariance, double dt, StampNs stamp_ns,
  std::optional<std::uint64_t> source_sequence, const std::string &producer_id)
{
  PendingMeasurement event;
  event.source = SourceKind::visual; event.timestamp_ns = stamp_ns; event.source_sequence = source_sequence;
  event.producer_id = producer_id; event.measurement = std::move(measurement); event.covariance = std::move(covariance); event.source_dt = dt;
  enqueue_measurement(std::move(event));
}

}  // namespace adaptive_odom_filter
