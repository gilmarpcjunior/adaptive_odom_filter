#include <adaptive_odom_filter/ekf_adaptive_tools.h>

#include <Eigen/Eigenvalues>

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace adaptive_odom_filter;

namespace {
void require(bool condition, const char *message)
{
  if (!condition) throw std::runtime_error(message);
}
void close(double actual, double expected, double tolerance, const char *message)
{
  if (std::abs(actual - expected) > tolerance) throw std::runtime_error(message);
}
}

int main()
{
  try {
    NativeState prior = NativeState::Zero();
    NativeCovariance P = NativeCovariance::Zero();
    P(3, 3) = 0.1;
    Eigen::VectorXd z(1); z << 0.2;
    Eigen::VectorXd h(1); h << 0.0;
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, 5); H(0, 3) = 1.0;
    Eigen::MatrixXd R(1, 1); R(0, 0) = 0.01;
    const auto scalar = AdaptiveOdomFilter::validated_linear_update(prior, P, z, h, H, R, SourceKind::wheel, 100.0, true);
    require(scalar.success, "scalar update failed");
    close(scalar.S(0, 0), 0.11, 1e-15, "scalar S must be HPHT+R, not half-scaled");
    close(scalar.K(3, 0), 10.0 / 11.0, 1e-14, "scalar Kalman gain mismatch");
    close(scalar.nis, 0.04 / 0.11, 1e-14, "scalar NIS mismatch");
    close(scalar.posterior_covariance(3, 3), 0.1 * 0.01 / 0.11, 1e-14, "Joseph covariance mismatch");

    NativeCovariance correlated = NativeCovariance::Identity() * 0.2;
    correlated(3, 4) = correlated(4, 3) = 0.04;
    Eigen::VectorXd z2(2); z2 << 0.3, -0.1;
    Eigen::VectorXd h2 = Eigen::VectorXd::Zero(2);
    Eigen::MatrixXd H2 = Eigen::MatrixXd::Zero(2, 5); H2(0, 3) = 1.0; H2(1, 4) = 1.0;
    Eigen::MatrixXd R2(2, 2); R2 << 0.03, 0.01, 0.01, 0.07;
    const auto correlated_result = AdaptiveOdomFilter::validated_linear_update(prior, correlated, z2, h2, H2, R2, SourceKind::wheel, 100.0, true);
    const Eigen::MatrixXd expected_S = H2 * correlated * H2.transpose() + R2;
    require(correlated_result.success, "correlated update failed");
    require(correlated_result.S.isApprox(0.5 * (expected_S + expected_S.transpose()), 1e-14), "non-diagonal S mismatch");
    require(correlated_result.R.isApprox(R2, 1e-14), "correlated R was not preserved");

    Eigen::MatrixXd near_R = Eigen::MatrixXd::Identity(2, 2) * 1e-10;
    NativeCovariance near_P = NativeCovariance::Identity();
    near_P(3, 4) = near_P(4, 3) = 0.999999;
    const auto near = AdaptiveOdomFilter::validated_linear_update(prior, near_P, z2, h2, H2, near_R, SourceKind::wheel, 1e9, true);
    require(near.success && near.S.allFinite() && near.K.allFinite(), "stable solve failed on valid near-singular S");
    Eigen::MatrixXd nonfinite_R = R2; nonfinite_R(0, 0) = std::numeric_limits<double>::quiet_NaN();
    require(!AdaptiveOdomFilter::validated_linear_update(prior, correlated, z2, h2, H2, nonfinite_R, SourceKind::wheel, 100.0, true).success, "nonfinite R accepted");

    Eigen::Matrix<double, 6, 6> identity_cov = Eigen::Matrix<double, 6, 6>::Identity();
    const auto identity_conversion = AdaptiveOdomFilter::convert_fastlio_covariance(identity_cov, Eigen::Vector3d::Zero());
    require(identity_conversion.status == CovarianceStatus::valid, "identity covariance conversion failed");
    require(identity_conversion.planar.isApprox(Eigen::Matrix3d::Identity(), 1e-14), "identity planar covariance mismatch");
    Eigen::Matrix<double, 6, 6> sentinel = Eigen::Matrix<double, 6, 6>::Identity();
    sentinel(0, 5) = sentinel(5, 0) = 0.25;
    sentinel(1, 5) = sentinel(5, 1) = -0.15;
    const auto sentinel_conversion = AdaptiveOdomFilter::convert_fastlio_covariance(sentinel, Eigen::Vector3d::Zero());
    require(sentinel_conversion.status == CovarianceStatus::valid, "sentinel covariance conversion failed");
    require(std::abs(sentinel_conversion.planar(0, 2) - 0.25) < 1e-14, "position-yaw cross covariance lost");
    auto zero_conversion = AdaptiveOdomFilter::convert_fastlio_covariance(Eigen::Matrix<double, 6, 6>::Zero(), Eigen::Vector3d::Zero());
    require(zero_conversion.reason_code == "zero", "zero covariance reason missing");
    auto asymmetric = identity_cov; asymmetric(0, 1) = 0.1; asymmetric(1, 0) = 0.3;
    require(AdaptiveOdomFilter::convert_fastlio_covariance(asymmetric, Eigen::Vector3d::Zero()).reason_code == "asymmetric", "asymmetry not rejected");
    auto indefinite = identity_cov; indefinite(0, 0) = -1.0;
    require(AdaptiveOdomFilter::convert_fastlio_covariance(indefinite, Eigen::Vector3d::Zero()).reason_code == "indefinite", "indefinite covariance not rejected");

    NativeState dynamics = NativeState::Zero();
    const double dt = 0.1, qa = 0.7, qw = 0.4;
    const auto Q = AdaptiveOdomFilter::process_noise_covariance(dynamics, dt, qa, qw);
    const double dt2 = dt * dt, dt3 = dt2 * dt;
    close(Q(0, 0), qa * dt3 / 3.0, 1e-12, "position Q block mismatch");
    close(Q(0, 3), qa * dt2 / 2.0, 1e-12, "position-velocity Q cross mismatch");
    close(Q(3, 3), qa * dt, 1e-12, "velocity Q block mismatch");
    close(Q(2, 2), qw * dt3 / 3.0, 1e-12, "yaw Q block mismatch");
    close(Q(2, 4), qw * dt2 / 2.0, 1e-12, "yaw-rate Q cross mismatch");
    close(Q(4, 4), qw * dt, 1e-12, "yaw-rate Q block mismatch");
    require(AdaptiveOdomFilter::process_noise_covariance(dynamics, 0.0, qa, qw).isZero(0), "Q(dt=0) not zero");
    require(AdaptiveOdomFilter::process_noise_covariance(dynamics, -0.1, qa, qw).isZero(0), "negative dt Q not rejected");
    Eigen::SelfAdjointEigenSolver<NativeCovariance> q_solver(Q);
    require(q_solver.info() == Eigen::Success && q_solver.eigenvalues().minCoeff() >= -1e-12, "Q is not PSD");

    const StampNs epoch = 1'786'403'242'586'165'000LL;
    require(join_stamp_ns(split_stamp_ns(epoch + 1)) == epoch + 1, "nanosecond timestamp identity lost");
    require(seconds_between(epoch + 1, epoch) == 1e-9, "nanosecond elapsed time mismatch");
    require(sha256_hex("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "SHA-256 implementation mismatch");

    std::cout << "v2_math_reference_ok\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "v2_math_reference_failed: " << error.what() << '\n';
    return 1;
  }
}
