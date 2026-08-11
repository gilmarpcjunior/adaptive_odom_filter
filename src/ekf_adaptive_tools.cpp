//=====================================================EKF-Fast-LIO2=====================================================================
//Institutions: Federal University of Minas Gerais (UFMG), Federal University of Ouro Preto (UFOP) and Instituto Tecnológico Vale (ITV)
//Description: This file is responsible for merging the wheel odometry with the IMU data and the Fast-LIO2 odometry.
//Milestones: 
//
//             Date: September 22, 2025
//             Description: New version of the code including visual odometry measurement.
//             Members: Gilmar Pereira da Cruz Júnior and Gabriel Malaquias
//             E-mails: gilmarpcruzjunior@gmail.com, gmdeoliveira@ymail.com
//=======================================================================================================================================

#include <adaptive_odom_filter/ekf_adaptive_tools.h>
#include <adaptive_odom_filter/alphaBetaFilter.h>
#include <iomanip>
#include <sstream>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigenvalues>

using namespace Eigen;
using namespace std;

namespace {

const char* diagnostic_source(adaptive_odom_filter::MeasurementKind kind) {
    switch (kind) {
        case adaptive_odom_filter::MeasurementKind::imu: return "imu";
        case adaptive_odom_filter::MeasurementKind::wheel: return "wheel";
        case adaptive_odom_filter::MeasurementKind::visual: return "visual";
        case adaptive_odom_filter::MeasurementKind::lidar: return "lidar";
    }
    return "unknown";
}

void json_string(std::ostream& out, const std::string& value) {
    out << "\"";
    for (const char c : value) {
        if (c == '\\') out << "\\\\";
        else if (c == '\"') out << "\\\"";
        else if (c == '\n') out << "\\n";
        else if (c == '\r') out << "\\r";
        else if (c == '\t') out << "\\t";
        else out << c;
    }
    out << "\"";
}

void json_number(std::ostream& out, double value) {
    if (std::isfinite(value)) out << std::setprecision(17) << value;
    else out << "null";
}

void json_vector(std::ostream& out, const Eigen::VectorXd& value) {
    out << "[";
    for (Eigen::Index i = 0; i < value.size(); ++i) {
        if (i) out << ",";
        json_number(out, value(i));
    }
    out << "]";
}

void json_matrix(std::ostream& out, const Eigen::MatrixXd& value) {
    out << "[";
    for (Eigen::Index i = 0; i < value.rows(); ++i) {
        if (i) out << ",";
        out << "[";
        for (Eigen::Index j = 0; j < value.cols(); ++j) {
            if (j) out << ",";
            json_number(out, value(i, j));
        }
        out << "]";
    }
    out << "]";
}

void json_string_array(std::ostream& out, const std::vector<std::string>& values) {
    out << "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (i) out << ",";
        json_string(out, values[i]);
    }
    out << "]";
}

void json_int_array(std::ostream& out, const std::vector<int>& values) {
    out << "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (i) out << ",";
        out << values[i];
    }
    out << "]";
}

void json_covariance_checks(std::ostream& out, const Eigen::MatrixXd& matrix) {
    const double symmetry = (matrix - matrix.transpose()).norm();
    Eigen::VectorXd eigenvalues;
    if (matrix.rows() > 0 && matrix.rows() == matrix.cols() && matrix.allFinite()) {
        const Eigen::MatrixXd symmetric = 0.5 * (matrix + matrix.transpose());
        eigenvalues = Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd>(symmetric).eigenvalues();
    }
    out << "{\"symmetry_error\":";
    json_number(out, symmetry);
    out << ",\"min_eigenvalue\":";
    json_number(out, eigenvalues.size() ? eigenvalues.minCoeff() : std::numeric_limits<double>::quiet_NaN());
    out << ",\"max_eigenvalue\":";
    json_number(out, eigenvalues.size() ? eigenvalues.maxCoeff() : std::numeric_limits<double>::quiet_NaN());
    out << "}";
}

}  // namespace

//------------------
// Constructor - Destructor
//------------------   
AdaptiveOdomFilter::AdaptiveOdomFilter(){
    // alocate memory
    allocateMemory();

    // initialization
    initialization();
    covariance_initialization();
}

AdaptiveOdomFilter::~AdaptiveOdomFilter() {
    stop();  
}

//**************************
// PRIVATE FUNCTIONS
//**************************
//------------------
// Auxliar functions
//------------------
void AdaptiveOdomFilter::allocateMemory(){
    _imuMeasure.resize(_N_IMU);
    _wheelMeasure.resize(_N_WHEEL);
    _lidarMeasure.resize(_N_LIDAR);
    _lidarMeasureL.resize(_N_LIDAR);
    _visualMeasure.resize(_N_VISUAL);
    _visualMeasureL.resize(_N_VISUAL);

    _E_imu.resize(_N_IMU,_N_IMU);
    _E_wheel.resize(_N_WHEEL,_N_WHEEL);
    _E_lidar.resize(_N_LIDAR,_N_LIDAR);
    _E_lidarL.resize(_N_LIDAR,_N_LIDAR);
    _E_visual.resize(_N_VISUAL,_N_VISUAL);
    _E_visualL.resize(_N_VISUAL,_N_VISUAL);
    _E_pred.resize(_N_STATES,_N_STATES);

    _X.resize(_N_STATES);
    _P.resize(_N_STATES,_N_STATES);

    _V.resize(_N_STATES);
    _PV.resize(_N_STATES,_N_STATES);
}

void AdaptiveOdomFilter::initialization(){
    // times and frequencies
    _imu_dt = 0.0005;
    _wheel_dt = 0.05;
    _lidar_dt = 0.1;
    _visual_dt = 0.005;

    _eps = 1e-9;
    _epsR = 1e-4;

    freq = 200;
    processAccelNoiseDensity = 0.01;
    processAngularAccelNoiseDensity = 0.01;

    // boolean
    _imuActivated = false;
    _lidarActivated = false;
    _wheelActivated = false;
    _visualActivated = false;
    _imuNew = false;
    _wheelNew = false;
    _lidarNew = false;
    _visualNew = false;    
    _firstVisual =  true;
    _firstLidar = true;  
    _lidarCovarianceIsTwist = false;
    _lidarCovarianceIsTwistL = false;
    _stateSequence = 0;
    _lastUpdateStamp = 0.0;
    _lastUpdateModel = '\0';

    enableImu = false;
    enableWheel = false;
    enableLidar = false;
    enableVisual = false;
    wheelUseVx = true;
    wheelUseWz = true;
    outputModelFilter = '\0';
    measurementReorderWindowSec = 0.05;

    _computing = false;

    // matrices and vectors
    _imuMeasure = Eigen::VectorXd::Zero(_N_IMU);
    _wheelMeasure = Eigen::VectorXd::Zero(_N_WHEEL);
    _lidarMeasure = Eigen::VectorXd::Zero(_N_LIDAR);
    _lidarMeasureL = Eigen::VectorXd::Zero(_N_LIDAR);
    _visualMeasure = Eigen::VectorXd::Zero(_N_VISUAL);
    _visualMeasureL = Eigen::VectorXd::Zero(_N_VISUAL);
    
    _E_imu = Eigen::MatrixXd::Zero(_N_IMU,_N_IMU);
    _E_lidar = Eigen::MatrixXd::Zero(_N_LIDAR,_N_LIDAR);
    _E_lidarL = Eigen::MatrixXd::Zero(_N_LIDAR,_N_LIDAR);
    _E_visual = Eigen::MatrixXd::Zero(_N_VISUAL,_N_VISUAL);
    _E_visualL = Eigen::MatrixXd::Zero(_N_VISUAL,_N_VISUAL);
    _E_wheel = Eigen::MatrixXd::Zero(_N_WHEEL,_N_WHEEL);
    _E_pred = Eigen::MatrixXd::Zero(_N_STATES,_N_STATES);

    // indirect measurement
    alpha_lidar = 1.0;
    alpha_visual = 0.999;

    // state initial
    _X = Eigen::VectorXd::Zero(_N_STATES);
    _P = Eigen::MatrixXd::Zero(_N_STATES,_N_STATES);
    _V = Eigen::VectorXd::Zero(_N_STATES);

    // covariance initial
    _P(0,0) = 0.1;   // x
    _P(1,1) = 0.1;   // y
    _P(2,2) = 0.1;   // z
    _P(3,3) = 0.1;   // roll
    _P(4,4) = 0.1;   // pitch
    _P(5,5) = 0.1;   // yaw
    _P(6,6) = 0.1;   // vx
    _P(7,7) = 0.1;   // vy
    _P(8,8) = 0.1;   // vz
    _P(9,9) = 0.1;   // wx
    _P(10,10) = 0.1;   // wy
    _P(11,11) = 0.1;   // wz

    // out data
    _V = _X;
    _PV = _P;

    minIntensity = 0.0;
    maxIntensity = 1.0;

    _velocityLiDARFilter.init(_N_LIDAR, 0.8, 0.2);
    _velocityVisualFilter.init(_N_VISUAL, 0.8, 0.2);
}

void AdaptiveOdomFilter::covariance_initialization(){
    // parameters
    lidar_type_func = 0;
    visual_type_func = 0;
    wheel_type_func = 0;

    lidarG = 1.0;
    visualG = 1.0;
    wheelGVx = 1.0;
    wheelGVy = 1.0;
    wheelGWz = 1.0;
    wheelOffset = 0.0;
    imuG = 1.0;
    experiment = 0;

    // adptive covariance constants - lidar odometry
    nCorner = 500.0; // 7000
    nSurf = 5000;    // 5400
    
    Gz = 0.0048;    // x [m]
    Gx = 0.0022;    // y [m]
    Gy = 0.0016;    // z [m]
    Gpsi = 0.0044;  // phi [rad]
    Gphi = 0.0052;  // theta [rad]
    Gtheta = 0.005; // psi [rad]

    Gvz = 0.001;    // x [m]
    Gvx = 0.001;    // y [m]
    Gvy = 0.001;    // z [m]
    Gvpsi = 0.001;  // phi [rad]
    Gvphi = 0.001;  // theta [rad]
    Gvtheta = 0.001; // psi [rad]

    l_min = 0.01;
}

//-----------------
// predict function
//-----------------
void AdaptiveOdomFilter::prediction_stage(double dt){
    Eigen::MatrixXd F(_N_STATES,_N_STATES);

    // jacobian's computation
    F = jacobian_state(_X, dt);

    // Priori state and covariance estimated
    _X = f_prediction_model(_X, dt);

    // Priori covariance
    _P = F*_P*F.transpose() + process_noise_covariance(dt);
    _P = 0.5 * (_P + _P.transpose());
}

Eigen::MatrixXd AdaptiveOdomFilter::process_noise_covariance(double dt) const {
    // White body-frame linear/angular acceleration spectral densities use
    // q*T^3/3, q*T^2/2, q*T for the constant-twist double integrators.
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(_N_STATES, _N_STATES);
    if (!(dt > 0.0) || !std::isfinite(dt)) return Q;
    const double qa = std::max(processAccelNoiseDensity, 0.0);
    const double qw = std::max(processAngularAccelNoiseDensity, 0.0);
    const double t2 = dt * dt / 2.0;
    const double t3 = dt * dt * dt / 3.0;
    Eigen::Matrix3d Rx, Ry, Rz, R, J;
    Rx = Eigen::AngleAxisd(_X(3), Eigen::Vector3d::UnitX());
    Ry = Eigen::AngleAxisd(_X(4), Eigen::Vector3d::UnitY());
    Rz = Eigen::AngleAxisd(_X(5), Eigen::Vector3d::UnitZ());
    R = Rz * Ry * Rx;
    J << 1.0, std::sin(_X(3)) * std::tan(_X(4)), std::cos(_X(3)) * std::tan(_X(4)),
         0.0, std::cos(_X(3)), -std::sin(_X(3)),
         0.0, std::sin(_X(3)) / std::cos(_X(4)), std::cos(_X(3)) / std::cos(_X(4));
    Q.block<3,3>(0,0) = qa * t3 * (R * R.transpose());
    Q.block<3,3>(0,6) = qa * t2 * R;
    Q.block<3,3>(6,0) = Q.block<3,3>(0,6).transpose();
    Q.block<3,3>(6,6) = qa * dt * Eigen::Matrix3d::Identity();
    Q.block<3,3>(3,3) = qw * t3 * (J * J.transpose());
    Q.block<3,3>(3,9) = qw * t2 * J;
    Q.block<3,3>(9,3) = Q.block<3,3>(3,9).transpose();
    Q.block<3,3>(9,9) = qw * dt * Eigen::Matrix3d::Identity();
    return 0.5 * (Q + Q.transpose());
}

//-----------------
// correction stage
//-----------------
void AdaptiveOdomFilter::correction_wheel_stage(double dt){
    const Eigen::VectorXd prior_state = _X;
    const Eigen::MatrixXd prior_covariance = _P;
    (void)dt;
    // A disabled component is omitted from H, R, and K, rather than
    // down-weighted. The ablation flags select vx-only, wz-only, or the
    // production full-wheel [vx, vy, wz] update. The vy=0 row is retained
    // only for the full-wheel configuration.
    std::vector<int> rows;
    if (wheelUseVx) rows.push_back(0);
    if (wheelUseVx && wheelUseWz) rows.push_back(1);
    if (wheelUseWz) rows.push_back(2);
    if (rows.empty()) return;
    const int m = static_cast<int>(rows.size());
    Eigen::VectorXd Y(m), hx(m), KY(_N_STATES);
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(m, _N_STATES);
    Eigen::MatrixXd K(_N_STATES,m), E = Eigen::MatrixXd::Zero(m,m), S(m,m);
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(_N_STATES,_N_STATES);
    const int state_indices[] = {6, 7, 11};
    for (int r = 0; r < m; ++r) {
        const int source = rows[r];
        hx(r) = _X(state_indices[source]);
        Y(r) = _wheelMeasure(source);
        H(r, state_indices[source]) = 1.0;
        for (int c = 0; c < m; ++c) E(r,c) = _E_wheel(source, rows[c]);
    }

    // Kalman's gain
    S = H*_P*H.transpose() + E;
    // K = _P*H.transpose()*S.inverse();
    Eigen::MatrixXd S_reg = S + _eps * Eigen::MatrixXd::Identity(S.rows(), S.cols());
    K = _P * H.transpose() * S_reg.completeOrthogonalDecomposition().pseudoInverse();

    // correction
    KY = K*(Y - hx);
    _X.block(0,0,3,1) = _X.block(0,0,3,1) + KY.block(0,0,3,1);
    _X(3) = atan2(sin(_X(3) + KY(3)), cos(_X(3) + KY(3)));
    _X(4) = atan2(sin(_X(4) + KY(4)), cos(_X(4) + KY(4)));
    _X(5) = atan2(sin(_X(5) + KY(5)), cos(_X(5) + KY(5)));
    _X.block(6,0,6,1) = _X.block(6,0,6,1) + KY.block(6,0,6,1);

    // _P = _P - K*H*_P;
    _P = (I - K*H)*_P*(I - K*H).transpose() + K*E*K.transpose();
    _P = 0.5 * (_P + _P.transpose());
    if (_activeDiagnosticMeasurement) {
        std::vector<std::string> row_names;
        std::vector<int> state_indices;
        const char* names[] = {"vx", "vy", "wz"};
        const int indices[] = {6, 7, 11};
        for (const int row : rows) { row_names.emplace_back(names[row]); state_indices.push_back(indices[row]); }
        write_diagnostic_update(*_activeDiagnosticMeasurement, "wheel", prior_state, prior_covariance, Y, hx, Y - hx, E, S, K, KY, H, row_names, state_indices, _activeDiagnosticEventDt, _activeDiagnosticSourceDt);
    }
}

void AdaptiveOdomFilter::correction_imu_stage(double dt){
    const Eigen::VectorXd prior_state = _X;
    const Eigen::MatrixXd prior_covariance = _P;
    (void)dt;
    Eigen::Matrix3d S, E;
    Eigen::Vector3d Y, hx;
    Eigen::MatrixXd H(3,_N_STATES), K(_N_STATES,3);
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(_N_STATES,_N_STATES);

    // measure model
    hx = _X.block(3,0,3,1);

    // IMU measurement
    Y = _imuMeasure.block(6,0,3,1); // roll pitch yaw

    // Jacobian of hx with respect to the states
    H = Eigen::MatrixXd::Zero(3,_N_STATES);
    H.block(0,3,3,3) = Eigen::MatrixXd::Identity(3,3);

    // covariance matrices
    E = _E_imu.block(6,6,3,3);

    // Kalman's gain
    S = H*_P*H.transpose() + E;
    // K = _P*H.transpose()*S.inverse();
    Eigen::MatrixXd S_reg = S + _eps * Eigen::MatrixXd::Identity(S.rows(), S.cols());
    K = _P * H.transpose() * S_reg.completeOrthogonalDecomposition().pseudoInverse();

    // The raw Livox path has no valid attitude estimate. When an attitude
    // source is enabled later, position rows remain suppressed consistently
    // in both the state and covariance updates.
    K.block(0, 0, 3, 3).setZero();

    // correction - state
    Eigen::VectorXd residues(3), KR(_N_STATES);
    residues(0) = atan2(sin(Y(0) - hx(0)), cos(Y(0) - hx(0)));
    residues(1) = atan2(sin(Y(1) - hx(1)), cos(Y(1) - hx(1)));
    residues(2) = atan2(sin(Y(2) - hx(2)), cos(Y(2) - hx(2)));
    KR = K*residues;

    // Position correction is intentionally suppressed here to match master logic.
    _X(3) = atan2(sin(_X(3) + KR(3)), cos(_X(3) + KR(3)));
    _X(4) = atan2(sin(_X(4) + KR(4)), cos(_X(4) + KR(4)));
    _X(5) = atan2(sin(_X(5) + KR(5)), cos(_X(5) + KR(5)));
    _X.block(6,0,6,1) = _X.block(6,0,6,1) + KR.block(6,0,6,1);

    // X = X + K*(Y - hx); 
    // correction - covariance
    // _P = _P - K*H*_P;
    _P = (I - K*H)*_P*(I - K*H).transpose() + K*E*K.transpose();
    _P = 0.5 * (_P + _P.transpose());
    if (_activeDiagnosticMeasurement) {
        write_diagnostic_update(*_activeDiagnosticMeasurement, "imu", prior_state, prior_covariance, Eigen::VectorXd(Y), Eigen::VectorXd(hx), residues, Eigen::MatrixXd(E), Eigen::MatrixXd(S), K, KR, H, {"roll", "pitch", "yaw"}, {3, 4, 5}, _activeDiagnosticEventDt, _activeDiagnosticSourceDt);
    }
}

void AdaptiveOdomFilter::correction_lidar_stage(double dt){
    const Eigen::VectorXd prior_state = _X;
    const Eigen::MatrixXd prior_covariance = _P;
    Eigen::MatrixXd K(_N_STATES,_N_LIDAR), S(_N_LIDAR,_N_LIDAR), G(_N_LIDAR,_N_LIDAR), Gl(_N_LIDAR,_N_LIDAR), Q(_N_LIDAR,_N_LIDAR);
    Eigen::VectorXd Y(_N_LIDAR), Y_raw(_N_LIDAR), hx(_N_LIDAR), KY(_N_STATES);
    Eigen::MatrixXd H(_N_LIDAR,_N_STATES); 
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(_N_STATES,_N_STATES);

    // measure model
    hx = _X.block(6,0,6,1);
    // lidar measurement
    if (_firstLidar){
        _lidarMeasureL = _lidarMeasure;
        _E_lidarL =_E_lidar;
        _lidarCovarianceIsTwistL = _lidarCovarianceIsTwist;
        _firstLidar = false;
    }
    Y_raw = indirect_odometry_measurement(_lidarMeasure, _lidarMeasureL, dt, 'l');
    Y = Y_raw;

    // Jacobian of hx with respect to the states
    H = Eigen::MatrixXd::Zero(_N_LIDAR,_N_STATES);
    H.block(0,6,6,6) = Eigen::MatrixXd::Identity(_N_LIDAR,_N_LIDAR);

    if (_lidarCovarianceIsTwist) {
        Q = _E_lidar;
    } else {
        // Propagate pose covariance through the pose-delta velocity model.
        G = jacobian_odometry_measurement(_lidarMeasure, _lidarMeasureL, dt, 'l');
        Gl = jacobian_odometry_measurementL(_lidarMeasure, _lidarMeasureL, dt, 'l');
        Q = G*_E_lidar*G.transpose();
        if (!_lidarCovarianceIsTwistL) {
            Q += Gl*_E_lidarL*Gl.transpose();
        }
    }
    Q = 0.5 * (Q + Q.transpose());

    // Kalman's gain
    S = H*_P*H.transpose() + Q;
    // K = _P*H.transpose()*S.inverse();
    Eigen::MatrixXd S_reg = S + _eps * Eigen::MatrixXd::Identity(S.rows(), S.cols());
    K = _P * H.transpose() * S_reg.completeOrthogonalDecomposition().pseudoInverse();

    // correction
    KY = K*(Y - hx);
    _X.block(0,0,3,1) = _X.block(0,0,3,1) + KY.block(0,0,3,1);
    _X(3) = atan2(sin(_X(3) + KY(3)), cos(_X(3) + KY(3)));
    _X(4) = atan2(sin(_X(4) + KY(4)), cos(_X(4) + KY(4)));
    _X(5) = atan2(sin(_X(5) + KY(5)), cos(_X(5) + KY(5)));
    _X.block(6,0,6,1) = _X.block(6,0,6,1) + KY.block(6,0,6,1);

    // _P = _P - K*H*_P;
    _P = (I - K*H)*_P*(I - K*H).transpose() + K*Q*K.transpose();
    _P = 0.5 * (_P + _P.transpose());

    if (_activeDiagnosticMeasurement) {
        write_diagnostic_update(*_activeDiagnosticMeasurement, "lidar", prior_state, prior_covariance, Y, hx, Y - hx, Q, S, K, KY, H, {"vx", "vy", "vz", "wx", "wy", "wz"}, {6, 7, 8, 9, 10, 11}, _activeDiagnosticEventDt, _activeDiagnosticSourceDt);
    }

    // last measurement
    _lidarMeasureL = _lidarMeasure;
    _E_lidarL = _E_lidar;
    _lidarCovarianceIsTwistL = _lidarCovarianceIsTwist;
}

void AdaptiveOdomFilter::correction_visual_stage(double dt){
    const Eigen::VectorXd prior_state = _X;
    const Eigen::MatrixXd prior_covariance = _P;
    Eigen::MatrixXd K(_N_STATES,_N_VISUAL), S(_N_VISUAL,_N_VISUAL), G(_N_VISUAL,_N_VISUAL), Gl(_N_VISUAL,_N_VISUAL), Q(_N_VISUAL,_N_VISUAL);
    Eigen::VectorXd Y(_N_VISUAL), Y_raw(_N_VISUAL), hx(_N_VISUAL), KY(_N_STATES);
    Eigen::MatrixXd H(_N_VISUAL,_N_STATES);
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(_N_STATES,_N_STATES);

    // measure model
    hx = _X.block(6,0,6,1);
    // visual measurement
    if (_firstVisual){
        _visualMeasureL = _visualMeasure;
        _firstVisual = false;
    }
    Y_raw = indirect_odometry_measurement(_visualMeasure, _visualMeasureL, dt, 'v');
    Y = _velocityVisualFilter.update(Y_raw, dt);

    // Jacobian of hx with respect to the states
    H = Eigen::MatrixXd::Zero(_N_VISUAL,_N_STATES);
    H.block(0,6,6,6) = Eigen::MatrixXd::Identity(_N_VISUAL,_N_VISUAL);

    // Error propagation
    G = jacobian_odometry_measurement(_visualMeasure, _visualMeasureL, dt, 'v');
    Gl = jacobian_odometry_measurementL(_visualMeasure, _visualMeasureL, dt, 'v');

    Q =  G*_E_visual*G.transpose() + Gl*_E_visualL*Gl.transpose();

    // Kalman's gain
    S = H*_P*H.transpose() + Q;
    // K = _P*H.transpose()*S.inverse();
    Eigen::MatrixXd S_reg = S + _eps * Eigen::MatrixXd::Identity(S.rows(), S.cols());
    K = _P * H.transpose() * S_reg.completeOrthogonalDecomposition().pseudoInverse();

    // correction
    KY = K*(Y - hx);
    _X.block(0,0,3,1) = _X.block(0,0,3,1) + KY.block(0,0,3,1);
    _X(3) = atan2(sin(_X(3) + KY(3)), cos(_X(3) + KY(3)));
    _X(4) = atan2(sin(_X(4) + KY(4)), cos(_X(4) + KY(4)));
    _X(5) = atan2(sin(_X(5) + KY(5)), cos(_X(5) + KY(5)));
    _X.block(6,0,6,1) = _X.block(6,0,6,1) + KY.block(6,0,6,1);

    // _P = _P - K*H*_P;
    _P = (I - K*H)*_P*(I - K*H).transpose() + K*Q*K.transpose();
    _P = 0.5 * (_P + _P.transpose());

    if (_activeDiagnosticMeasurement) {
        write_diagnostic_update(*_activeDiagnosticMeasurement, "visual", prior_state, prior_covariance, Y, hx, Y - hx, Q, S, K, KY, H, {"vx", "vy", "vz", "wx", "wy", "wz"}, {6, 7, 8, 9, 10, 11}, _activeDiagnosticEventDt, _activeDiagnosticSourceDt);
    }

    // last measurement
    _visualMeasureL = _visualMeasure;
    _E_visualL = _E_visual;
}

//---------
// Models
//---------
VectorXd AdaptiveOdomFilter::f_prediction_model(const VectorXd &x, double dt){
    // state: {x, y, z, roll, pitch, yaw, vx, vy, vz, wx, wy, wz}
    //        {         (world)         }{        (body)        }
    Eigen::Matrix3d R, Rx, Ry, Rz, J;
    Eigen::VectorXd xp(_N_STATES), Axdt(6), xNew(_N_STATES);
    Eigen::MatrixXd A(6,6);

    xNew = x;
    xNew.block(7,0,4,1) = Eigen::VectorXd::Zero(4);

    // Rotation matrix
    Rx = Eigen::AngleAxisd(x(3), Eigen::Vector3d::UnitX());
    Ry = Eigen::AngleAxisd(x(4), Eigen::Vector3d::UnitY());
    Rz = Eigen::AngleAxisd(x(5), Eigen::Vector3d::UnitZ());
    R = Rz*Ry*Rx;
    
    // Jacobian matrix
    J << 1.0, sin(x(3))*tan(x(4)), cos(x(3))*tan(x(4)),
            0.0, cos(x(3)), -sin(x(3)),
            0.0, sin(x(3))/cos(x(4)), cos(x(3))/cos(x(4));
    
    // model
    A = Eigen::MatrixXd::Identity(6,6);
    A.block(0,0,3,3) = R;
    A.block(3,3,3,3) = J;

    // displacement
    Axdt = A*xNew.block(6,0,6,1)*dt;
    // position
    xp.block(0,0,3,1) = x.block(0,0,3,1) + Axdt.block(0,0,3,1);
    // orientation
    xp(3) = atan2(sin(x(3) + Axdt(3)), cos(x(3) + Axdt(3)));
    xp(4) = atan2(sin(x(4) + Axdt(4)), cos(x(4) + Axdt(4)));
    xp(5) = atan2(sin(x(5) + Axdt(5)), cos(x(5) + Axdt(5))); 
    // velocity
    xp.block(6,0,6,1) = x.block(6,0,6,1);

    return xp;
}

VectorXd AdaptiveOdomFilter::indirect_odometry_measurement(const VectorXd &u, const VectorXd &ul, double dt, char type){
    Eigen::Matrix3d R, Rx, Ry, Rz, J;
    Eigen::VectorXd up, u_diff; 
    Eigen::MatrixXd A; 
    int measure_dim = 0;

    // model
    switch (type){
        case 'l':
            measure_dim = _N_LIDAR;
            up.resize(_N_LIDAR);
            u_diff.resize(_N_LIDAR);
            A.resize(_N_LIDAR,_N_LIDAR); 
            A = Eigen::MatrixXd::Zero(_N_LIDAR,_N_LIDAR);

            break;
        case 'v':
            measure_dim = _N_VISUAL;
            up.resize(_N_VISUAL);
            u_diff.resize(_N_VISUAL);
            A.resize(_N_VISUAL,_N_VISUAL); 
            A = Eigen::MatrixXd::Zero(_N_VISUAL,_N_VISUAL);
            
            break;
        
        default:
            return Eigen::VectorXd();
    }

    if (dt <= _eps) {
        return Eigen::VectorXd::Zero(measure_dim);
    }

    // Rotation matrix
    Rx = Eigen::AngleAxisd(ul(3), Eigen::Vector3d::UnitX());
    Ry = Eigen::AngleAxisd(ul(4), Eigen::Vector3d::UnitY());
    Rz = Eigen::AngleAxisd(ul(5), Eigen::Vector3d::UnitZ());
    R = Rz*Ry*Rx;
    
    // Jacobian matrix
    J << 1.0, sin(ul(3))*tan(ul(4)), cos(ul(3))*tan(ul(4)),
            0.0, cos(ul(3)), -sin(ul(3)),
            0.0, sin(ul(3))/cos(ul(4)), cos(ul(3))/cos(ul(4));
    
    u_diff.block(0,0,3,1) = (u.block(0,0,3,1) - ul.block(0,0,3,1));
    u_diff(3) = atan2(sin(u(3) - ul(3)),cos(u(3) - ul(3)));
    u_diff(4) = atan2(sin(u(4) - ul(4)),cos(u(4) - ul(4)));
    u_diff(5) = atan2(sin(u(5) - ul(5)),cos(u(5) - ul(5)));

    // model
    switch (type){
        case 'l':                
            u_diff = alpha_lidar*u_diff;

            break;
        case 'v':
            u_diff = alpha_visual*u_diff;

            break;
        
        default:
            break;
    }

    A.block(0,0,3,3) = R.transpose();
    A.block(3,3,3,3) = J.inverse();

    up = A * u_diff / dt;

    return up;

}

//----------
// Jacobians
//----------
MatrixXd AdaptiveOdomFilter::jacobian_state(const VectorXd &x, double dt){
    Eigen::MatrixXd J(_N_STATES,_N_STATES);
    Eigen::VectorXd f0(_N_STATES), f1(_N_STATES), x_plus(_N_STATES);

    f0 = f_prediction_model(x, dt);

    double delta = 0.0001;
    for (int i = 0; i < _N_STATES; ++i){
        x_plus = x;
        x_plus(i) = x_plus(i) + delta;

        f1 = f_prediction_model(x_plus, dt);
        
        J.block(0,i,_N_STATES,1) = (f1 - f0)/delta;       
        J(3,i) = atan2(sin(f1(3) - f0(3)),cos(f1(3) - f0(3)))/delta;
        J(4,i) = atan2(sin(f1(4) - f0(4)),cos(f1(4) - f0(4)))/delta;
        J(5,i) = atan2(sin(f1(5) - f0(5)),cos(f1(5) - f0(5)))/delta; 
    }

    return J;
}

MatrixXd AdaptiveOdomFilter::jacobian_odometry_measurement(const VectorXd &u, const VectorXd &ul, double dt, char type){
    Eigen::MatrixXd J;
    Eigen::VectorXd f0(_N_LIDAR), f1(_N_LIDAR), u_plus(_N_LIDAR);
    double delta;

    switch (type){
        case 'l':
            J.resize(_N_LIDAR,_N_LIDAR);
            f0.resize(_N_LIDAR);
            f1.resize(_N_LIDAR);
            u_plus.resize(_N_LIDAR);

            f0 = indirect_odometry_measurement(u, ul, dt, 'l');

            delta = 0.0000001;
            for (int i = 0; i < _N_LIDAR; ++i){
                u_plus = u;
                u_plus(i) = u_plus(i) + delta;

                f1 = indirect_odometry_measurement(u_plus, ul, dt, 'l');
            
                J.block(0,i,_N_LIDAR,1) = (f1 - f0)/delta;       
                J(3,i) = atan2(sin(f1(3) - f0(3)), cos(f1(3) - f0(3)))/delta;
                J(4,i) = atan2(sin(f1(4) - f0(4)), cos(f1(4) - f0(4)))/delta;
                J(5,i) = atan2(sin(f1(5) - f0(5)), cos(f1(5) - f0(5)))/delta; 
            }

            break;
        case 'v':
            J.resize(_N_VISUAL,_N_VISUAL);
            f0.resize(_N_VISUAL);
            f1.resize(_N_VISUAL);
            u_plus.resize(_N_VISUAL);

            f0 = indirect_odometry_measurement(u, ul, dt, 'v');

            delta = 0.0000001;
            for (int i = 0; i < _N_VISUAL; ++i){
                u_plus = u;
                u_plus(i) = u_plus(i) + delta;

                f1 = indirect_odometry_measurement(u_plus, ul, dt, 'v');
            
                J.block(0,i,_N_VISUAL,1) = (f1 - f0)/delta;       
                J(3,i) = atan2(sin(f1(3) - f0(3)),cos(f1(3) - f0(3)))/delta;
                J(4,i) = atan2(sin(f1(4) - f0(4)),cos(f1(4) - f0(4)))/delta;
                J(5,i) = atan2(sin(f1(5) - f0(5)),cos(f1(5) - f0(5)))/delta; 
            }

            break;
        
        default:
            break;
    }

    return J;
}

MatrixXd AdaptiveOdomFilter::jacobian_odometry_measurementL(const VectorXd &u, const VectorXd &ul, double dt, char type){
    Eigen::MatrixXd J;
    Eigen::VectorXd f0(_N_LIDAR), f1(_N_LIDAR), ul_plus(_N_LIDAR);
    double delta;

    switch (type){
        case 'l':
            J.resize(_N_LIDAR,_N_LIDAR);
            f0.resize(_N_LIDAR);
            f1.resize(_N_LIDAR);
            ul_plus.resize(_N_LIDAR);

            f0 = indirect_odometry_measurement(u, ul, dt, 'l');

            delta = 0.0000001;
            for (int i = 0; i < _N_LIDAR; ++i){
                ul_plus = ul;
                ul_plus(i) = ul_plus(i) + delta;

                f1 = indirect_odometry_measurement(u, ul_plus, dt, 'l');
            
                J.block(0,i,_N_LIDAR,1) = (f1 - f0)/delta;       
                J(3,i) = atan2(sin(f1(3) - f0(3)), cos(f1(3) - f0(3)))/delta;
                J(4,i) = atan2(sin(f1(4) - f0(4)), cos(f1(4) - f0(4)))/delta;
                J(5,i) = atan2(sin(f1(5) - f0(5)), cos(f1(5) - f0(5)))/delta;
            }

            break;
        case 'v':
            J.resize(_N_VISUAL,_N_VISUAL);
            f0.resize(_N_VISUAL);
            f1.resize(_N_VISUAL);
            ul_plus.resize(_N_VISUAL);

            f0 = indirect_odometry_measurement(u, ul, dt, 'v');

            delta = 0.0000001;
            for (int i = 0; i < _N_VISUAL; ++i){
                ul_plus = ul;
                ul_plus(i) = ul_plus(i) + delta;

                f1 = indirect_odometry_measurement(u, ul_plus, dt, 'v');
            
                J.block(0,i,_N_VISUAL,1) = (f1 - f0)/delta;       
                J(3,i) = atan2(sin(f1(3) - f0(3)), cos(f1(3) - f0(3)))/delta;
                J(4,i) = atan2(sin(f1(4) - f0(4)), cos(f1(4) - f0(4)))/delta;
                J(5,i) = atan2(sin(f1(5) - f0(5)), cos(f1(5) - f0(5)))/delta;
            }

            break;
        
        default:
            break;
    }

    return J;
}

//--------------
// run
//--------------
void AdaptiveOdomFilter::enqueue_measurement(PendingMeasurement measurement){
    std::lock_guard<std::mutex> lock(_mutex);

    const bool enabled =
        (measurement.kind == adaptive_odom_filter::MeasurementKind::imu && enableImu) ||
        (measurement.kind == adaptive_odom_filter::MeasurementKind::wheel && enableWheel) ||
        (measurement.kind == adaptive_odom_filter::MeasurementKind::lidar && enableLidar) ||
        (measurement.kind == adaptive_odom_filter::MeasurementKind::visual && enableVisual);
    if (!enabled) {
        write_diagnostic_event(measurement, "disabled", 0.0, measurement.source_dt);
        return;
    }

    measurement.sequence = _nextMeasurementSequence++;
    if (!std::isfinite(measurement.stamp)) {
        double latest_stamp = _haveEventStamp ? _lastEventStamp : 0.0;
        for (const auto& pending : _pendingMeasurements) {
            latest_stamp = std::max(latest_stamp, pending.stamp);
        }
        measurement.stamp = latest_stamp + std::max(measurement.source_dt, _eps);
    }

    if (!std::isfinite(measurement.stamp)) {
        RCLCPP_WARN(rclcpp::get_logger("adaptive_odom_filter"),
                    "Dropping measurement with non-finite timestamp");
        return;
    }
    _maxSeenStamp = std::max(_maxSeenStamp, measurement.stamp);
    if (_haveEventStamp &&
        measurement.stamp + _eps < _lastEventStamp - measurementReorderWindowSec) {
        RCLCPP_WARN(rclcpp::get_logger("adaptive_odom_filter"),
                    "Dropping late measurement at %.9f; processed time is %.9f "
                    "and reorder window is %.3f s",
                    measurement.stamp, _lastEventStamp, measurementReorderWindowSec);
        write_diagnostic_event(measurement, "stale_rejected", 0.0, measurement.source_dt);
        return;
    }

    _haveEnqueueWallTime = true;
    _lastEnqueueWallTime = std::chrono::steady_clock::now();
    _pendingMeasurements.push_back(std::move(measurement));
    std::stable_sort(
        _pendingMeasurements.begin(), _pendingMeasurements.end(),
        [](const PendingMeasurement& lhs, const PendingMeasurement& rhs){
            if (lhs.stamp != rhs.stamp) {
                return lhs.stamp < rhs.stamp;
            }
            const int lhs_order = adaptive_odom_filter::measurement_kind_order(lhs.kind);
            const int rhs_order = adaptive_odom_filter::measurement_kind_order(rhs.kind);
            if (lhs_order != rhs_order) {
                return lhs_order < rhs_order;
            }
            return lhs.sequence < rhs.sequence;
        });
}

void AdaptiveOdomFilter::process_measurement(const PendingMeasurement& measurement){
    const std::size_t source_index = static_cast<std::size_t>(measurement.kind);
    if (_haveEventStamp && measurement.stamp + _eps < _lastEventStamp) {
        RCLCPP_WARN(rclcpp::get_logger("adaptive_odom_filter"),
                    "Dropping stale measurement at %.9f below processed time %.9f",
                    measurement.stamp, _lastEventStamp);
        write_diagnostic_event(measurement, "stale_rejected", 0.0, measurement.source_dt);
        return;
    }
    const bool first_source_measurement = !_haveSourceStamp[source_index];
    double source_dt = measurement.source_dt;
    if (!first_source_measurement) {
        if (measurement.stamp <= _lastSourceStamp[source_index] + _eps) {
            RCLCPP_WARN(rclcpp::get_logger("adaptive_odom_filter"),
                        "Dropping duplicate/decreasing source timestamp %.9f",
                        measurement.stamp);
            write_diagnostic_event(measurement, "duplicate_rejected", 0.0, source_dt);
            return;
        }
        source_dt = measurement.stamp - _lastSourceStamp[source_index];
    }
    _lastSourceStamp[source_index] = measurement.stamp;
    _haveSourceStamp[source_index] = true;

    double event_dt = 0.0;
    if (_haveEventStamp) {
        event_dt = measurement.stamp - _lastEventStamp;
        if (event_dt > _eps) {
            prediction_stage(event_dt);
        }
    }
    _lastEventStamp = measurement.stamp;
    _activeDiagnosticMeasurement = &measurement;
    _activeDiagnosticEventDt = event_dt;
    _activeDiagnosticSourceDt = source_dt;
    _haveEventStamp = true;

    if (measurement.kind == adaptive_odom_filter::MeasurementKind::imu) {
        if (measurement.measurement.size() > 5) {
            _imuGyroHistory.add(measurement.stamp, measurement.measurement(5), measurement.sequence);
        }
        if (!enableImu) {
            return;
        }
        _imuMeasure = measurement.measurement;
        _E_imu = measurement.covariance;
        _imu_dt = std::max(source_dt, 0.0);
        correction_imu_stage(_imu_dt);
        if (outputModelFilter == '\0' || outputModelFilter == 'i') {
            _V = _X;
            _PV = _P;
            _lastUpdateModel = 'i';
            _lastUpdateStamp = measurement.stamp;
            ++_stateSequence;
        }
        return;
    }

    if (measurement.kind == adaptive_odom_filter::MeasurementKind::wheel) {
        if (!enableWheel || first_source_measurement || source_dt <= _eps) {
            return;
        }
        _wheelMeasure = measurement.measurement;
        if (wheel_type_func == 1) {
            _E_wheel = measurement.covariance;
        } else {
            double omegaz_imu = measurement.omegaz_imu;
            if (const auto associated = _imuGyroHistory.latest_not_later_than(measurement.stamp, 0.010)) {
                omegaz_imu = associated->wz;
            } else {
                ++_missingCausalImuAssociations;
            }
            // Do not fabricate d when no causal gyro sample is available.
            // The configured non-adaptive covariance is the safe fallback.
            _E_wheel = std::isfinite(omegaz_imu)
                ? wheelOdometryAdaptiveCovariance(_wheelMeasure(2), omegaz_imu)
                : measurement.covariance;
        }
        _wheel_dt = source_dt;
        correction_wheel_stage(_wheel_dt);
        if (outputModelFilter == '\0' || outputModelFilter == 'w') {
            _V = _X;
            _PV = _P;
            _lastUpdateModel = 'w';
            _lastUpdateStamp = measurement.stamp;
            ++_stateSequence;
        }
        return;
    }

    if (measurement.kind == adaptive_odom_filter::MeasurementKind::lidar) {
        if (!enableLidar) {
            return;
        }
        _lidarMeasure = measurement.measurement;
        _E_lidar = measurement.covariance;
        _lidarCovarianceIsTwist = measurement.covariance_is_twist;
        _lidar_dt = std::max(source_dt, 0.0);
        if (first_source_measurement || source_dt <= _eps) {
            _lidarMeasureL = _lidarMeasure;
            _E_lidarL = _E_lidar;
            _lidarCovarianceIsTwistL = _lidarCovarianceIsTwist;
            _firstLidar = false;
            return;
        }
        correction_lidar_stage(_lidar_dt);
        if (outputModelFilter == '\0' || outputModelFilter == 'l') {
            _V = _X;
            _PV = _P;
            _lastUpdateModel = 'l';
            _lastUpdateStamp = measurement.stamp;
            ++_stateSequence;
        }
        return;
    }

    if (measurement.kind == adaptive_odom_filter::MeasurementKind::visual) {
        if (!enableVisual) {
            return;
        }
        _visualMeasure = measurement.measurement;
        _E_visual = measurement.covariance;
        _visual_dt = std::max(source_dt, 0.0);
        if (first_source_measurement || source_dt <= _eps) {
            _visualMeasureL = _visualMeasure;
            _E_visualL = _E_visual;
            _firstVisual = false;
            return;
        }
        correction_visual_stage(_visual_dt);
        if (outputModelFilter == '\0' || outputModelFilter == 'v') {
            _V = _X;
            _PV = _P;
            _lastUpdateModel = 'v';
            _lastUpdateStamp = measurement.stamp;
            ++_stateSequence;
        }
    }
}

void AdaptiveOdomFilter::run(){
    rclcpp::Rate idle_rate(std::max(freq, 1.0));
    while (_running && rclcpp::ok()) {
        PendingMeasurement measurement;
        bool have_measurement = false;
        {
            std::lock_guard<std::mutex> lock(_mutex);
            const double reorder_window = std::max(measurementReorderWindowSec, 0.0);
            const bool watermark_ready = !_pendingMeasurements.empty() &&
                _pendingMeasurements.front().stamp <= _maxSeenStamp - reorder_window;
            const bool idle_flush = !_pendingMeasurements.empty() && _haveEnqueueWallTime &&
                std::chrono::duration<double>(std::chrono::steady_clock::now() - _lastEnqueueWallTime).count() >= reorder_window;
            if (watermark_ready || idle_flush) {
                measurement = std::move(_pendingMeasurements.front());
                _pendingMeasurements.erase(_pendingMeasurements.begin());
                have_measurement = true;
                process_measurement(measurement);
            }
        }
        if (!have_measurement) {
            idle_rate.sleep();
        }
    }
}

//---------------------------
// covariances functions
//---------------------------
MatrixXd AdaptiveOdomFilter::adaptive_covariance(double fCorner, double fSurf){
    Eigen::MatrixXd Q(6,6);
    double cov_x = l_min;
    double cov_y = l_min;
    double cov_z = l_min;
    double cov_phi = l_min;
    double cov_psi = l_min;
    double cov_theta = l_min;
    
    // heuristic
    switch(lidar_type_func){
        case 0:
            cov_x     = lidarG*((nCorner - min(fCorner,nCorner))/nCorner + l_min);
            cov_y     = lidarG*((nCorner - min(fCorner,nCorner))/nCorner + l_min);
            cov_psi   = lidarG*((nCorner - min(fCorner,nCorner))/nCorner + l_min);
            cov_z     = lidarG*((nSurf - min(fSurf,nSurf))/nSurf + l_min);
            cov_phi   = lidarG*((nSurf - min(fSurf,nSurf))/nSurf + l_min);
            cov_theta = lidarG*((nSurf - min(fSurf,nSurf))/nSurf + l_min);
            break;
        case 1:
            cov_x     = lidarG*exp(-lidarG*(nCorner - min(fCorner,nCorner))/nCorner) + l_min;
            cov_y     = lidarG*exp(-lidarG*(nCorner - min(fCorner,nCorner))/nCorner) + l_min;
            cov_psi   = lidarG*exp(-lidarG*(nCorner - min(fCorner,nCorner))/nCorner) + l_min;
            cov_z     = lidarG*exp(-lidarG*(nSurf -   min(fSurf,nSurf))/nSurf) + l_min;
            cov_phi   = lidarG*exp(-lidarG*(nSurf -   min(fSurf,nSurf))/nSurf) + l_min;
            cov_theta = lidarG*exp(-lidarG*(nSurf -   min(fSurf,nSurf))/nSurf) + l_min;
            break;
    }
    
    Q = MatrixXd::Zero(6,6);
    Q(0,0) = Gx*cov_x;
    Q(1,1) = Gy*cov_y;
    Q(2,2) = Gz*cov_z;
    Q(3,3) = Gphi*cov_phi;
    Q(4,4) = Gtheta*cov_theta;
    Q(5,5) = Gpsi*cov_psi;

    return Q;
}

MatrixXd AdaptiveOdomFilter::adaptive_visual_covariance(double IntensityIn){
    Eigen::MatrixXd Q(6,6);
    double cov = l_min;
    double Intensity;

    Intensity = (IntensityIn - minIntensity)/(maxIntensity - minIntensity);
    
    // heuristic
    switch(visual_type_func){
        case 0:
            cov = visualG*((1.0 - min(Intensity,1.0))/1.0 + l_min);
            break;
        case 1:
            cov = visualG*exp(-visualG*Intensity) + l_min;
            break;
    }
    
    flush_pending_measurements();
    std::lock_guard<std::mutex> lock(_mutex);
    if (_diagnosticStream.is_open()) {
        _diagnosticStream.flush();
        _diagnosticStream.close();
    }
    return Q;
}

MatrixXd AdaptiveOdomFilter::wheelOdometryAdaptiveCovariance(double omegaz_wheel_odom, double omegaz_imu){
    Eigen::MatrixXd E = Eigen::MatrixXd::Zero(3,3);

    E(0,0) = gamma_vx * abs(omegaz_wheel_odom - omegaz_imu) + delta_vx;
    E(1,1) = wheelOffset;
    E(2,2) = gamma_omegaz * abs(omegaz_wheel_odom - omegaz_imu) + delta_omegaz;

    return E;
}     

//**************************
// PUBLIC FUNCTIONS
void AdaptiveOdomFilter::write_diagnostic_event(
    const PendingMeasurement& measurement, const char* decision,
    double event_dt, double source_dt) {
    if (!_diagnosticsEnabled || !_diagnosticStream.is_open()) return;
    _diagnosticStream << "{\"record_type\":\"measurement_event\",\"source\":";
    json_string(_diagnosticStream, diagnostic_source(measurement.kind));
    _diagnosticStream << ",\"enabled\":" << (decision && std::string(decision) != "disabled" ? "true" : "false")
                      << ",\"decision\":";
    json_string(_diagnosticStream, decision ? decision : "unknown");
    _diagnosticStream << ",\"source_sequence\":" << measurement.sequence
                      << ",\"arrival_timestamp\":";
    json_number(_diagnosticStream, measurement.arrival_timestamp);
    _diagnosticStream << ",\"record_timestamp\":null,\"header_timestamp\":";
    json_number(_diagnosticStream, measurement.stamp);
    _diagnosticStream << ",\"processed_timestamp\":";
    json_number(_diagnosticStream, _lastEventStamp);
    _diagnosticStream << ",\"event_dt\":";
    json_number(_diagnosticStream, event_dt);
    _diagnosticStream << ",\"source_dt\":";
    json_number(_diagnosticStream, source_dt);
    _diagnosticStream << ",\"configuration_hash\":";
    json_string(_diagnosticStream, _diagnosticsConfigurationHash);
    _diagnosticStream << "}\n";
    _diagnosticStream.flush();
}

void AdaptiveOdomFilter::write_diagnostic_update(
    const PendingMeasurement& measurement, const char* source,
    const Eigen::VectorXd& prior_state,
    const Eigen::MatrixXd& prior_covariance,
    const Eigen::VectorXd& z, const Eigen::VectorXd& h,
    const Eigen::VectorXd& innovation, const Eigen::MatrixXd& R,
    const Eigen::MatrixXd& S, const Eigen::MatrixXd& K,
    const Eigen::VectorXd& Kr, const Eigen::MatrixXd& H,
    const std::vector<std::string>& row_names,
    const std::vector<int>& state_indices, double event_dt, double source_dt) {
    if (!_diagnosticsEnabled || !_diagnosticStream.is_open()) return;
    _diagnosticStream << "{\"record_type\":\"ekf_update\",\"source\":";
    json_string(_diagnosticStream, source ? source : "unknown");
    _diagnosticStream << ",\"enabled\":true,\"decision\":\"processed\",\"source_sequence\":"
                      << measurement.sequence << ",\"arrival_timestamp\":";
    json_number(_diagnosticStream, measurement.arrival_timestamp);
    _diagnosticStream << ",\"record_timestamp\":null,\"header_timestamp\":";
    json_number(_diagnosticStream, measurement.stamp);
    _diagnosticStream << ",\"processed_timestamp\":";
    json_number(_diagnosticStream, measurement.stamp);
    _diagnosticStream << ",\"event_dt\":";
    json_number(_diagnosticStream, event_dt);
    _diagnosticStream << ",\"source_dt\":";
    json_number(_diagnosticStream, source_dt);
    _diagnosticStream << ",\"late_decision\":\"accepted\",\"prior_state\":";
    json_vector(_diagnosticStream, prior_state);
    _diagnosticStream << ",\"posterior_state\":";
    json_vector(_diagnosticStream, _X);
    _diagnosticStream << ",\"prior_covariance\":";
    json_matrix(_diagnosticStream, prior_covariance);
    _diagnosticStream << ",\"posterior_covariance\":";
    json_matrix(_diagnosticStream, _P);
    _diagnosticStream << ",\"z\":";
    json_vector(_diagnosticStream, z);
    _diagnosticStream << ",\"h_x\":";
    json_vector(_diagnosticStream, h);
    _diagnosticStream << ",\"innovation_r\":";
    json_vector(_diagnosticStream, innovation);
    _diagnosticStream << ",\"R\":";
    json_matrix(_diagnosticStream, R);
    _diagnosticStream << ",\"S\":";
    json_matrix(_diagnosticStream, S);
    _diagnosticStream << ",\"K\":";
    json_matrix(_diagnosticStream, K);
    _diagnosticStream << ",\"Kr\":";
    json_vector(_diagnosticStream, Kr);
    _diagnosticStream << ",\"H\":";
    json_matrix(_diagnosticStream, H);
    _diagnosticStream << ",\"measurement_row_names\":";
    json_string_array(_diagnosticStream, row_names);
    _diagnosticStream << ",\"state_indices\":";
    json_int_array(_diagnosticStream, state_indices);
    _diagnosticStream << ",\"covariance_checks\":{\"prior\":";
    json_covariance_checks(_diagnosticStream, prior_covariance);
    _diagnosticStream << ",\"posterior\":";
    json_covariance_checks(_diagnosticStream, _P);
    _diagnosticStream << ",\"R\":";
    json_covariance_checks(_diagnosticStream, R);
    _diagnosticStream << ",\"S\":";
    json_covariance_checks(_diagnosticStream, S);
    _diagnosticStream << "},\"configuration_hash\":";
    json_string(_diagnosticStream, _diagnosticsConfigurationHash);
    _diagnosticStream << ",\"state_update_sequence\":" << _stateSequence
                      << ",\"update_model\":";
    json_string(_diagnosticStream, source ? source : "unknown");
    _diagnosticStream << "}\n";
    _diagnosticStream.flush();
}

void AdaptiveOdomFilter::configure_diagnostics(
    bool enabled, const std::string& path, const std::string& configuration_hash) {
    std::lock_guard<std::mutex> lock(_mutex);
    if (_diagnosticStream.is_open()) _diagnosticStream.close();
    _diagnosticsEnabled = enabled && !path.empty();
    _diagnosticsPath = path;
    _diagnosticsConfigurationHash = configuration_hash;
    if (_diagnosticsEnabled) {
        _diagnosticStream.open(_diagnosticsPath, std::ios::out | std::ios::app);
        if (!_diagnosticStream.is_open()) {
            _diagnosticsEnabled = false;
            RCLCPP_ERROR(rclcpp::get_logger("adaptive_odom_filter"),
                         "Could not open diagnostic trace: %s", _diagnosticsPath.c_str());
        }
    }
}

void AdaptiveOdomFilter::flush_pending_measurements() {
    std::lock_guard<std::mutex> lock(_mutex);
    while (!_pendingMeasurements.empty()) {
        PendingMeasurement measurement = std::move(_pendingMeasurements.front());
        _pendingMeasurements.erase(_pendingMeasurements.begin());
        process_measurement(measurement);
    }
    if (_diagnosticStream.is_open()) _diagnosticStream.flush();
}

//**************************
//----------
// Datas
//----------
void AdaptiveOdomFilter::correction_imu_data(VectorXd imu, MatrixXd E_imu, double dt, double stamp){
    PendingMeasurement measurement;
    measurement.arrival_timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    measurement.kind = adaptive_odom_filter::MeasurementKind::imu;
    measurement.stamp = stamp;
    measurement.source_dt = dt;
    measurement.measurement = std::move(imu);
    measurement.covariance = std::move(E_imu);

    enqueue_measurement(std::move(measurement));
}

void AdaptiveOdomFilter::correction_wheel_data(VectorXd wheel_odom, MatrixXd E_wheel, double dt, double omegaz_imu, double stamp){
    PendingMeasurement measurement;
    measurement.arrival_timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    measurement.kind = adaptive_odom_filter::MeasurementKind::wheel;
    measurement.stamp = stamp;
    measurement.source_dt = dt;
    measurement.measurement = std::move(wheel_odom);
    measurement.covariance = std::move(E_wheel);
    measurement.omegaz_imu = omegaz_imu;

    enqueue_measurement(std::move(measurement));
}

void AdaptiveOdomFilter::correction_lidar_data(VectorXd lidar_odom, MatrixXd E_lidar, double dt, double corner, double surf, bool covariance_is_twist, double stamp){
    PendingMeasurement measurement;
    measurement.arrival_timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    measurement.kind = adaptive_odom_filter::MeasurementKind::lidar;
    measurement.stamp = stamp;
    measurement.source_dt = dt;
    measurement.measurement = std::move(lidar_odom);
    measurement.corner = corner;
    measurement.surf = surf;
    measurement.covariance_is_twist = covariance_is_twist && lidar_type_func == 2;

    measurement.covariance = lidar_type_func == 2
        ? lidarG * std::move(E_lidar)
        : adaptive_covariance(corner, surf);
    enqueue_measurement(std::move(measurement));
}

void AdaptiveOdomFilter::correction_visual_data(VectorXd visual_odom, MatrixXd E_visual, double dt, double averageIntensity, double stamp){
    PendingMeasurement measurement;
    measurement.arrival_timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
    measurement.kind = adaptive_odom_filter::MeasurementKind::visual;
    measurement.stamp = stamp;
    measurement.source_dt = dt;
    measurement.measurement = std::move(visual_odom);
    measurement.covariance = visual_type_func == 2
        ? std::move(E_visual)
        : adaptive_visual_covariance(averageIntensity);
    measurement.average_intensity = averageIntensity;

    enqueue_measurement(std::move(measurement));
}

//------------------
// filter control - verfica aqui
// -----------------
void AdaptiveOdomFilter::get_state(VectorXd &X_state, MatrixXd &E_state) {
    char unused_model = '\0';
    (void)get_state(X_state, E_state, unused_model);
}

void AdaptiveOdomFilter::get_state_snapshot(StateSnapshot &snapshot) {
    std::lock_guard<std::mutex> lock(_mutex);
    snapshot.state = _V;
    snapshot.covariance = _PV;
    snapshot.timestamp = _lastUpdateStamp;
    snapshot.sequence = _stateSequence;
    snapshot.update_model = _lastUpdateModel;
}

double AdaptiveOdomFilter::get_last_update_stamp() {
    std::lock_guard<std::mutex> lock(_mutex);
    return _lastUpdateStamp;
}

uint64_t AdaptiveOdomFilter::get_state(VectorXd &X_state, MatrixXd &E_state, char &last_update_model) {
    std::lock_guard<std::mutex> lock(_mutex);
    // get the last state updated
    X_state = _V;
    E_state = _PV;
    last_update_model = _lastUpdateModel;
    return _stateSequence;
}

void AdaptiveOdomFilter::set_initial_state(VectorXd X_state, MatrixXd E_state){
    std::lock_guard<std::mutex> lock(_mutex);
    // priori stare
    _X = X_state;
    _P = E_state;
}

void AdaptiveOdomFilter::start() {
    _running = true;
    _thread = std::thread(&AdaptiveOdomFilter::run, this);
}

void AdaptiveOdomFilter::stop() {
    _running = false;
    if (_thread.joinable()) {
        _thread.join();
    }
    flush_pending_measurements();
    std::lock_guard<std::mutex> lock(_mutex);
    if (_diagnosticStream.is_open()) {
        _diagnosticStream.flush();
        _diagnosticStream.close();
    }
}
