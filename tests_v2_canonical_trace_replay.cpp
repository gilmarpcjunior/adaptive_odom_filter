#include <adaptive_odom_filter/ekf_adaptive_tools.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
using namespace adaptive_odom_filter;
namespace {
struct Row { CanonicalEvent e; int score{}; double gx{},gy{},gyaw{}; };
std::vector<std::string> split(const std::string &s) { std::vector<std::string> v; std::string x; std::istringstream in(s); while (std::getline(in,x,',')) v.push_back(x); return v; }
double d(const std::vector<std::string>&v,size_t i){ return std::stod(v.at(i)); }
long long n(const std::vector<std::string>&v,size_t i){ return std::stoll(v.at(i)); }
}
int main(int argc,char**argv) { try {
  std::string trace, output; double qa=.01,qw=.01,ls=1,vxr=1,wzr=1;
  for(int i=1;i<argc;++i){std::string a=argv[i]; auto take=[&](double &x){if(++i>=argc)throw std::runtime_error("missing value");x=std::stod(argv[i]);}; if(a=="--trace"){if(++i>=argc)throw std::runtime_error("missing trace");trace=argv[i];}else if(a=="--output"){if(++i>=argc)throw std::runtime_error("missing output");output=argv[i];}else if(a=="--qa")take(qa);else if(a=="--qw")take(qw);else if(a=="--lidar-scale")take(ls);else if(a=="--vx-r")take(vxr);else if(a=="--wz-r")take(wzr);else throw std::runtime_error("unknown arg "+a);}
  if(trace.empty()||output.empty()||!std::isfinite(qa)||!std::isfinite(qw)||!std::isfinite(ls)||!std::isfinite(vxr)||!std::isfinite(wzr)||qa<0||qw<0||ls<=0||vxr<=0||wzr<=0) throw std::runtime_error("invalid arguments");
  std::ifstream in(trace); if(!in) throw std::runtime_error("trace open failed"); std::vector<Row> rows; std::string line;
  while(std::getline(in,line)){if(line.empty())continue;auto v=split(line);Row r; if(v.at(0)=="L"){ if(v.size()!=50)throw std::runtime_error("bad lidar row");r.e.source=SourceKind::lidar;r.e.timestamp_ns=n(v,1);r.e.source_sequence=static_cast<std::uint64_t>(n(v,2));r.score=static_cast<int>(n(v,3));r.e.producer_id="ros_fastlio";r.e.measurement=Eigen::VectorXd::Zero(6);for(int i=0;i<6;++i)r.e.measurement(i)=d(v,4+i);r.e.covariance=Eigen::MatrixXd(6,6);for(int i=0;i<36;++i)r.e.covariance(i/6,i%6)=d(v,10+i);r.e.covariance_status=static_cast<int>(n(v,46))?CovarianceStatus::valid:CovarianceStatus::invalid;r.e.covariance_reason=static_cast<int>(n(v,46))?"valid":"zero_covariance";r.gx=d(v,47);r.gy=d(v,48);r.gyaw=d(v,49);} else if(v.at(0)=="W"){if(v.size()!=9)throw std::runtime_error("bad wheel row");r.e.source=SourceKind::wheel;r.e.timestamp_ns=n(v,1);r.e.source_sequence=static_cast<std::uint64_t>(n(v,2));r.e.producer_id="ros_corrected_wheel";r.e.measurement=Eigen::VectorXd::Zero(3);r.e.measurement(0)=d(v,3);r.e.measurement(2)=d(v,4);r.e.covariance=Eigen::MatrixXd::Zero(3,3);r.e.covariance(0,0)=d(v,5);r.e.covariance(0,2)=d(v,6);r.e.covariance(2,0)=d(v,6);r.e.covariance(2,2)=d(v,7);r.e.covariance_reason="valid";}else throw std::runtime_error("unknown trace row");rows.push_back(std::move(r));}
  std::sort(rows.begin(),rows.end(),[](const Row&a,const Row&b){if(a.e.timestamp_ns!=b.e.timestamp_ns)return a.e.timestamp_ns<b.e.timestamp_ns;return static_cast<int>(a.e.source)<static_cast<int>(b.e.source);});
  AdaptiveOdomFilter f;f.enableLidar=true;f.enableWheel=true;f.measurementReorderWindowSec=0.;f.processAccelNoiseDensity=qa;f.processAngularAccelNoiseDensity=qw;f.lidarPoseScale=ls;f.wheelVxCovarianceInflation=vxr;f.wheelWzCovarianceInflation=wzr;std::ofstream out(output);if(!out)throw std::runtime_error("output open failed");out<<std::setprecision(17)<<"t,ekf_x,ekf_y,ekf_yaw,gt_x,gt_y,gt_yaw\n";for(const auto&r:rows){auto z=f.process(r.e);if(r.e.source==SourceKind::lidar&&r.score){const auto&s=z.snapshot;if(!s.state_valid||!s.native_state.allFinite()||!s.native_covariance.allFinite())throw std::runtime_error("invalid scoreable state");out<<static_cast<double>(r.e.timestamp_ns)*1e-9<<','<<s.native_state(0)<<','<<s.native_state(1)<<','<<s.native_state(2)<<','<<r.gx<<','<<r.gy<<','<<r.gyaw<<'\n';}}
  f.finalize_stream("canonical_trace_replay");std::cout<<"canonical_trace_replay_ok\n";return 0;
} catch(const std::exception&e){std::cerr<<"canonical_trace_replay_failed: "<<e.what()<<'\n';return 1;}}
