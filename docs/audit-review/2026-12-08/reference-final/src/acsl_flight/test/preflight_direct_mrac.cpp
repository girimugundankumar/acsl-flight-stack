// SPDX-License-Identifier: BSD-3-Clause
// Offline-only configuration check using the production helper and platform constants.
#include "direct_geometric_mrac.hpp"
#include "quadm.hpp"
#include "qrbp.hpp"
#include "x8.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
using nlohmann::json;
template<class Matrix> json rows(const Matrix& m){json out=json::array();
 for(int i=0;i<m.rows();++i){json row=json::array();for(int j=0;j<m.cols();++j)row.push_back(m(i,j));out.push_back(row);}return out;}
int main(int argc,char** argv){
 json report={{"passed",false},{"scope","offline inertia, reference damping and inertia-induced gain admissibility; not full-aircraft flight certification"}};
 try{
  if(argc!=3)throw std::invalid_argument("Expected platform and gain-file path");
  const std::string platform=argv[1];report["platform"]=platform;report["gain_file"]=argv[2];
  Eigen::Matrix3d J0;
  if(platform=="quadm")J0=_quadm_::inertia_matrix_q;
  else if(platform=="qrbp"){J0=_qrbp_::inertia_matrix_q;report["compiled_ZEDF9P"]=ZEDF9P;}
  else if(platform=="x8")J0=_x8_::inertia_matrix_q;
  else throw std::invalid_argument("Unknown platform");
  report["nominal_inertia_kg_m2"]=rows(J0);
  std::ifstream file(argv[2]);if(!file)throw std::invalid_argument("Cannot open gains file");json j;file>>j;
  report["declared_uncertainty"]=j.at("DIRECT_MRAC").at("inertia_uncertainty");
  report["reference_decay_per_s"]=j.at("DIRECT_MRAC").at("reference_decay");
  if(j.value("rotational_design",std::string("legacy"))!="direct_mrac_v1")
   throw std::invalid_argument("This preflight check requires direct_mrac_v1 selection");
  _direct_mrac_::Controller controller;controller.configureFromJson(j,J0);
  const auto& c=controller.config();const auto& result=controller.certificate();
  report["absolute_spectral_uncertainty_bound_kg_m2"]=c.inertia_uncertainty_norm_bound;
  report["inertia_lower_bound_kg_m2"]=result.inertia_lower_bound;
  report["nominal_damping_min_kg_m2_per_s"]=result.nominal_damping_min;
  report["robust_damping_lower_bound_kg_m2_per_s"]=result.damping_lower_bound;
  report["inertia_gain_offset_bounds_Kx_Kr_Theta"]=rows(result.inertia_gain_offset_bounds);
  report["inner_gain_offset_radii"]=rows(c.projection_inner);
  report["remaining_Theta_budget_for_additional_matched_coefficients"]=result.remaining_theta_budget;
  report["additional_matched_coefficients_still_require_offline_bound"]=true;
  report["gate_and_leakage_match_nominal_proof"]=c.deadzone_end==0.&&c.leakage.isZero();
  report["passed"]=true;
 }catch(const std::exception& e){report["error"]=e.what();}
 std::cout<<report.dump(2)<<"\n";return report["passed"].get<bool>()?0:1;
}
