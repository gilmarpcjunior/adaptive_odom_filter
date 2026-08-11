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

#include "settings_adaptive_filter.h"
#include <adaptive_odom_filter/alphaBetaFilter.h>
#include <adaptive_odom_filter/timestamped_measurements.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using namespace Eigen;
using namespace std;

//-----------------------------
// Adaptive EKF class
//-----------------------------
class AdaptiveOdomFilter{

private:
    // Measure
    Eigen::VectorXd _imuMeasure, _wheelMeasure, _lidarMeasure, _lidarMeasureL, _visualMeasure, _visualMeasureL;

    // Measure Covariance
    Eigen::MatrixXd _E_imu, _E_wheel, _E_lidar, _E_lidarL, _E_visual, _E_visualL, _E_pred;

    // States and covariances
    Eigen::VectorXd _X, _V;
    Eigen::MatrixXd _P, _PV;

    // pose and velocities
    Eigen::VectorXd _pose, _velocities;

    // Times
    double _imu_dt;
    double _wheel_dt;
    double _lidar_dt;
    double _visual_dt;
    double _eps;
    double _epsR;

    // number of state or measure vectors
    int _N_STATES = 12;
    int _N_IMU = 9; 
    int _N_WHEEL = 3; 
    int _N_LIDAR = 6;
    int _N_VISUAL = 6;

    alphaBetaFilter _velocityLiDARFilter;
    alphaBetaFilter _velocityVisualFilter;
    
    // boolean
    bool _imuActivated;
    bool _wheelActivated;
    bool _lidarActivated;
    bool _visualActivated;
    bool _imuNew;
    bool _wheelNew;
    bool _lidarNew;
    bool _visualNew;
    bool _velComp;
    bool _firstVisual;
    bool _firstLidar;
    bool _computing;
    bool _lidarCovarianceIsTwist;
    bool _lidarCovarianceIsTwistL;
    uint64_t _stateSequence;
    double _lastUpdateStamp;
    char _lastUpdateModel;

    // variáveis de controle
    bool _running = false;
    std::thread _thread;
    std::mutex _mutex;

    struct PendingMeasurement {
        adaptive_odom_filter::MeasurementKind kind;
        double stamp{std::numeric_limits<double>::quiet_NaN()};
        double source_dt{0.0};
        std::uint64_t sequence{0};
        Eigen::VectorXd measurement;
        Eigen::MatrixXd covariance;
        double corner{0.0};
        double surf{0.0};
        double average_intensity{0.0};
        double omegaz_imu{std::numeric_limits<double>::quiet_NaN()};
        bool covariance_is_twist{false};
        double arrival_timestamp{std::numeric_limits<double>::quiet_NaN()};
    };

    std::vector<PendingMeasurement> _pendingMeasurements;
    std::uint64_t _nextMeasurementSequence{0};
    double _maxSeenStamp{0.0};
    std::array<double, 4> _lastSourceStamp{};
    std::array<bool, 4> _haveSourceStamp{};
    bool _haveEventStamp{false};
    double _lastEventStamp{0.0};
    adaptive_odom_filter::CausalImuGyroHistory _imuGyroHistory;
    std::uint64_t _missingCausalImuAssociations{0};
    bool _haveEnqueueWallTime{false};
    std::chrono::steady_clock::time_point _lastEnqueueWallTime{};

    bool _diagnosticsEnabled{false};
    std::ofstream _diagnosticStream;
    std::string _diagnosticsPath;
    std::string _diagnosticsConfigurationHash;
    const PendingMeasurement* _activeDiagnosticMeasurement{nullptr};
    double _activeDiagnosticEventDt{0.0};
    double _activeDiagnosticSourceDt{0.0};

    void write_diagnostic_event(const PendingMeasurement& measurement,
                                const char* decision,
                                double event_dt, double source_dt);
    void write_diagnostic_update(const PendingMeasurement& measurement,
                                 const char* source,
                                 const Eigen::VectorXd& prior_state,
                                 const Eigen::MatrixXd& prior_covariance,
                                 const Eigen::VectorXd& z,
                                 const Eigen::VectorXd& h,
                                 const Eigen::VectorXd& innovation,
                                 const Eigen::MatrixXd& R,
                                 const Eigen::MatrixXd& S,
                                 const Eigen::MatrixXd& K,
                                 const Eigen::VectorXd& Kr,
                                 const Eigen::MatrixXd& H,
                                 const std::vector<std::string>& row_names,
                                 const std::vector<int>& state_indices,
                                 double event_dt, double source_dt);

    void enqueue_measurement(PendingMeasurement measurement);
    void process_measurement(const PendingMeasurement& measurement);

    //------------------
    // Auxliar functions
    //------------------
    void allocateMemory();

    void initialization();

    void covariance_initialization();

    //-----------------
    // predict function
    //-----------------
    void prediction_stage(double dt);
    Eigen::MatrixXd process_noise_covariance(double dt) const;

    //-----------------
    // correction stage
    //-----------------
    void correction_wheel_stage(double dt);

    void correction_imu_stage(double dt);

    void correction_lidar_stage(double dt);

    void correction_visual_stage(double dt);

    //---------
    // Models
    //---------
    VectorXd f_prediction_model(const VectorXd &x, double dt);

    VectorXd indirect_odometry_measurement(const VectorXd &u, const VectorXd &ul, double dt, char type);

    //----------
    // Jacobians
    //----------
    MatrixXd jacobian_state(const VectorXd &x, double dt);

    MatrixXd jacobian_odometry_measurement(const VectorXd &u, const VectorXd &ul, double dt, char type);

    MatrixXd jacobian_odometry_measurementL(const VectorXd &u, const VectorXd &ul, double dt, char type);

    //----------------
    // run
    //----------------
    void run();

    //---------------------------
    // covariances functions
    //---------------------------
    MatrixXd adaptive_covariance(double fCorner, double fSurf);

    MatrixXd adaptive_visual_covariance(double IntensityIn);

    MatrixXd wheelOdometryAdaptiveCovariance(double omegaz_wheel_odom, double omegaz_imu);


public:
    struct StateSnapshot {
        Eigen::VectorXd state;
        Eigen::MatrixXd covariance;
        double timestamp{0.0};
        std::uint64_t sequence{0};
        char update_model{'\0'};
    };

    //------------------
    // Filter settings
    //------------------
    bool enableImu;
    bool enableWheel;
    bool enableLidar;
    bool enableVisual;
    bool wheelUseVx;
    bool wheelUseWz;
    double measurementReorderWindowSec;
    double freq;
    double processAccelNoiseDensity;
    double processAngularAccelNoiseDensity;

    float alpha_lidar;
    float alpha_visual;

    //------------------
    // Covariance settings
    //------------------
    float lidarG;
    float visualG;
    float wheelGVx;
    float wheelGVy;
    float wheelGWz;
    float wheelOffset;
    float imuG;

    int experiment;

    float gamma_vx;
    float gamma_omegaz;
    float delta_vx;
    float delta_omegaz;

    int lidar_type_func;
    int visual_type_func;
    int wheel_type_func;

    // adaptive covariance - lidar odometry
    double nCorner, nSurf; 
    double Gx, Gy, Gz, Gphi, Gtheta, Gpsi;
    double Gvx, Gvy, Gvz, Gvphi, Gvtheta, Gvpsi;
    float l_min;

    double minIntensity; 
    double maxIntensity; 
    char outputModelFilter;

    //------------------
    // Constructor -  Destructor
    //------------------   
    AdaptiveOdomFilter();
    ~AdaptiveOdomFilter();
    
    //----------
    // Datas - ok
    //----------
    void correction_imu_data(VectorXd imu, MatrixXd E_imu, double dt,
                             double stamp = std::numeric_limits<double>::quiet_NaN());

    void correction_wheel_data(VectorXd wheel_odom, MatrixXd E_wheel, double dt, double omegaz_imu,
                               double stamp = std::numeric_limits<double>::quiet_NaN());

    void correction_lidar_data(VectorXd lidar_odom, MatrixXd E_lidar, double dt, double corner, double surf,
                               bool covariance_is_twist = false,
                               double stamp = std::numeric_limits<double>::quiet_NaN());

    void correction_visual_data(VectorXd visual_odom, MatrixXd E_visual, double dt, double averageIntensity,
                                double stamp = std::numeric_limits<double>::quiet_NaN());

    //------------------
    // filter control
    // -----------------
    void get_state(VectorXd &X_state, MatrixXd &E_state);

    uint64_t get_state(VectorXd &X_state, MatrixXd &E_state, char &last_update_model);

    void get_state_snapshot(StateSnapshot &snapshot);

    void configure_diagnostics(bool enabled, const std::string& path,
                               const std::string& configuration_hash = {});

    void flush_pending_measurements();

    double get_last_update_stamp();

    void set_initial_state(VectorXd X_state, MatrixXd E_state);

    void start();     // inicia a thread

    void stop();      // para a thread

};
