// SPDX-License-Identifier: BSD-3-Clause
#include "direct_geometric_mrac.hpp"
#include <Eigen/Geometry>
#include <nlohmann/json.hpp>
#include <iostream>
#include <random>
#include <stdexcept>
using namespace Eigen;
using namespace _direct_mrac_;
static unsigned checks=0;
static void check(bool ok,const char* text){++checks;if(!ok)throw std::runtime_error(text);}
static Matrix3d rotation(double r,double p,double y){return (AngleAxisd(y,Vector3d::UnitZ())*AngleAxisd(p,Vector3d::UnitY())*AngleAxisd(r,Vector3d::UnitX())).toRotationMatrix();}
static Config configuration(){Config c;c.reference_decay<<35.,30.,5.5;c.inertia_uncertainty_norm_bound=.0011;c.reference_attitude_gain=10.;c.attitude_torque_gain=.1061757;
 c.adaptation_rates<<.1,.001,.01;c.projection_inner<<.25,.007,.1;c.projection_outer<<.4,.011,.15;return c;}
int main(){try{
 Matrix3d J0;J0<<.00677586,.00000121,.00000914,.00000121,.00639639,.00000215,.00000914,.00000215,.01061757;
 Controller controller;const Config cfg=configuration();controller.configure(cfg,J0);
 std::mt19937 rng(6052);std::uniform_real_distribution<double> d(-1.,1.);
 const auto random3=[&](){return Vector3d(d(rng),d(rng),d(rng));};
 const Matrix3d D=cfg.reference_decay.asDiagonal();
 check((controller.nominal_gains().kx+D*J0).norm()<1.e-14,"nominal Kx=-D J0, not -J0 D");
 check((D*J0-J0*D).norm()>1.e-4,"nominal inertia and unequal reference rates do not commute");
 const auto certificate=controller.certificate();
 check(certificate.inertia_lower_bound>0.&&certificate.damping_lower_bound>0.,"offline certificate has strict positive margins");
 for(int n=0;n<1000;++n){
  Matrix3d H=Matrix3d::NullaryExpr([&](){return d(rng);});H=(.5*(H+H.transpose())).eval();H*=.8*cfg.inertia_uncertainty_norm_bound/H.norm();
  const Matrix3d J=J0+H;
  check(SelfAdjointEigenSolver<Matrix3d>((J*D+D*J)/2.).eigenvalues().minCoeff()>=certificate.damping_lower_bound-1.e-12,"declared uncertainty guarantees damping throughout random inertia set");
  Gains ideal;ideal.kx=-D*J;ideal.kr=J;
  ideal.theta=nominalGyroGains(J,cfg.feature_scales);
  for(int i=6;i<10;++i)for(int j=0;j<3;++j)ideal.theta(i,j)=.001*d(rng);
  const auto& base=controller.nominal_gains();
  check((ideal.kx-base.kx).norm()<cfg.projection_inner(0)&&(ideal.kr-base.kr).norm()<cfg.projection_inner(1)&&(ideal.theta-base.theta).norm()<cfg.projection_inner(2),"test ideal controller gains admissible");
  State state;state.reference_rate=random3();
  const auto fill=[&](auto& matrix,double radius){for(int k=0;k<matrix.size();++k)matrix.data()[k]=d(rng);matrix*=radius/matrix.norm();};
  fill(state.delta_kx,.9*cfg.projection_outer(0));fill(state.delta_kr,.9*cfg.projection_outer(1));fill(state.delta_theta,.9*cfg.projection_outer(2));
  Input in;in.Q=rotation(3*d(rng),2*d(rng),3*d(rng));in.weights<<2.,2.4,3.5;
  in.omega=random3();in.desired_rate=random3();in.desired_rate_dot=random3();in.matched_features=random3();in.nominal_aero_moment=.01*random3();
  const auto out=controller.evaluate(state,in);const auto gains=controller.gains(state);
  const Vector3d direct=gains.kx.transpose()*in.omega+gains.kr.transpose()*out.reference_command-gains.theta.transpose()*out.regressor-cfg.attitude_torque_gain*out.gradient-in.nominal_aero_moment;
  check((out.torque-direct).norm()<1.e-12,"direct Kx Kr Theta control law");
  const Vector3d physical_F=-in.omega.cross(J*in.omega)+ideal.theta.bottomRows<4>().transpose()*out.regressor.tail<4>();
  check((physical_F-ideal.theta.transpose()*out.regressor).norm()<1.e-12,"complete gyroscopic and matched-feature parameterization");
  const Matrix3d ex=gains.kx-ideal.kx,er=gains.kr-ideal.kr;const Theta et=gains.theta-ideal.theta;
  const Vector3d edot=J.ldlt().solve(out.torque+in.nominal_aero_moment+physical_F)-out.reference_dot;
  const Vector3d matched=-J*D*out.rate_error-cfg.attitude_torque_gain*out.gradient+
     ex.transpose()*in.omega+er.transpose()*out.reference_command-et.transpose()*out.regressor;
  check((J*edot-matched).norm()<1.e-11,"direct matching rate-error equation with protected attitude feedback");
  const double derivative=cfg.attitude_torque_gain*out.gradient.dot(in.omega-in.desired_rate)+
    cfg.attitude_torque_gain/cfg.reference_attitude_gain*out.reference_error.dot(out.reference_dot-in.desired_rate_dot)+
    out.rate_error.dot(J*edot)+(ex.array()*out.kx_dot.array()).sum()/cfg.adaptation_rates(0)+
    (er.array()*out.kr_dot.array()).sum()/cfg.adaptation_rates(1)+(et.array()*out.theta_dot.array()).sum()/cfg.adaptation_rates(2);
  const double bound=-cfg.attitude_torque_gain/cfg.reference_attitude_gain*out.reference_error.dot(D*out.reference_error)-out.rate_error.dot(J*D*out.rate_error);
  check(derivative<=bound+1.e-10,"joint direct-MRAC Lyapunov inequality");
  const double eps=1.e-6;const Vector3d eta=in.omega-in.desired_rate;
  const Matrix3d step=AngleAxisd(eps*eta.norm(),eta.normalized()).toRotationMatrix();
  const auto U=[&](const Matrix3d& Q){return (in.weights.asDiagonal()*(Matrix3d::Identity()-Q)).trace();};
  check(std::abs((U(in.Q*step)-U(in.Q*step.transpose()))/(2*eps)-out.gradient.dot(eta))<1.e-8,"independent attitude potential derivative");
  check((gains.kx+D*gains.kr).norm()>1.e-3,"controller gains are independent and not one inertia estimate");
  check((gains.kr-gains.kr.transpose()).norm()>1.e-6,"direct Kr is not forced to be a symmetric physical parameter");
 }
 // At perfect attitude/rate tracking with nonzero rates, exact ideal gains
 // reproduce the full physical torque, without an inertia-estimate API.
 State s;Input in;in.weights<<2.,2.4,3.5;in.omega<<2.,0.,0.;in.desired_rate=in.omega;s.reference_rate=in.omega;
 const auto spin=controller.evaluate(s,in);
 check((spin.torque-in.omega.cross(J0*in.omega)).norm()<1.e-12,"single-axis spin includes off-diagonal square-rate torque");
 in.Q=rotation(.2,-.3,.7);auto out=controller.command(in);
 check(out.rate_error.isZero(),"warm start at measured rate");const auto initial=controller.state();controller.advance(.01);
 check((controller.state().reference_rate-initial.reference_rate).norm()>1.e-5,"attitude-aware rate reference advances");
 // A second sample introduces rate mismatch and independent direct-gain updates.
 in.omega<<.3,-.2,.5;controller.command(in);controller.advance(.01);
 const auto updated=controller.gains(controller.state());
 check((updated.kx+D*updated.kr).norm()>1.e-7,"online gains evolve independently of physical inertia identities");
 bool caught=false;try{controller.advance(.01);}catch(const std::invalid_argument&){caught=true;}check(caught,"no double advancement");
 // Projection metric property, outer-boundary tangency and safe sampled gain bounds.
 for(int n=0;n<100;++n){Matrix3d X=Matrix3d::Random();X*=.4/X.norm();Matrix3d Y=Matrix3d::Random();bool active=false;
  const auto P=projectGainDerivative(X,Y,.25,.4,active);
  check((X.array()*P.array()).sum()<=1.e-12,"outer gain-ball invariance");}
 Config fast=cfg;fast.adaptation_rates*=100.;controller.configure(fast,J0);in=Input{};in.weights<<2.,2.4,3.5;in.Q=rotation(.3,-.4,1.2);
 for(int n=0;n<50;++n){in.omega=random3();controller.command(in);controller.advance(.01);const auto& st=controller.state();
  check(st.delta_kx.norm()<=fast.projection_outer(0)+1.e-12&&st.delta_kr.norm()<=fast.projection_outer(1)+1.e-12&&st.delta_theta.norm()<=fast.projection_outer(2)+1.e-12,"discrete direct-gain bounds");}
 for(int bad=0;bad<6;++bad){Config c=cfg;if(bad==0)c.reference_decay(1)=0.;if(bad==1)c.adaptation_rates(1)=-1.;
  if(bad==2)c.projection_outer(0)=c.projection_inner(0);if(bad==3)c.leakage(0)=-1.;if(bad==4)c.feature_scales(1)=0.;if(bad==5)c.deadzone_start=c.deadzone_end=.1;
  caught=false;try{controller.configure(c,J0);}catch(const std::invalid_argument&){caught=true;}check(caught,"invalid direct configuration rejected");}
 controller.configure(cfg,J0);in.Q=Matrix3d::Identity();in.Q(0,0)=-1.;caught=false;try{controller.command(in);}catch(const std::invalid_argument&){caught=true;}check(caught,"improper rotation rejected");
 // Reject a stable diagonal reference whose J-weighted damping is indefinite.
 Matrix3d noncommuting;noncommuting<<1.,.9,0.,.9,1.,0.,0.,0.,1.;
 Config unsafe=cfg;unsafe.reference_decay<<1.,10.,2.;unsafe.inertia_uncertainty_norm_bound=0.;
 caught=false;try{controller.configure(unsafe,noncommuting);}catch(const std::invalid_argument&){caught=true;}
 check(caught,"positive D and SPD J alone are insufficient");
 for(int bad=0;bad<9;++bad){Config c=cfg;
  if(bad==0)c.inertia_uncertainty_norm_bound=-.1;
  if(bad==1)c.inertia_uncertainty_norm_bound=std::numeric_limits<double>::quiet_NaN();
  if(bad==2)c.inertia_uncertainty_norm_bound=std::numeric_limits<double>::infinity();
  if(bad==3)c.inertia_uncertainty_norm_bound=certificate.nominal_damping_min/c.reference_decay.maxCoeff();
  if(bad==4)c.inertia_uncertainty_norm_bound=.1;
  if(bad>=5&&bad<=7)c.projection_inner(bad-5)=.5*certificate.inertia_gain_offset_bounds(bad-5);
  if(bad==8)c.reference_decay(0)=std::numeric_limits<double>::infinity();
  caught=false;try{controller.configure(c,J0);}catch(const std::invalid_argument&){caught=true;}check(caught,"invalid uncertainty, boundary damping or insufficient gain radius rejected");}
 // A scalar diagonal still reproduces the previous reference equations.
 Config scalar=cfg;scalar.reference_decay.setConstant(35.);controller.configure(scalar,J0);
 in.Q=rotation(.2,-.3,.5);in.omega<<.2,.4,-.3;in.desired_rate<<.3,-.4,.1;in.desired_rate_dot<<-.1,.2,.3;
 s.reference_rate<<.7,-.2,.1;const auto equal=controller.evaluate(s,in);
 const Vector3d previous=35.*in.desired_rate+in.desired_rate_dot-scalar.reference_attitude_gain*equal.gradient;
 check((equal.reference_command-previous).norm()<1.e-13&&(equal.reference_dot+35.*s.reference_rate-previous).norm()<1.e-13,"equal diagonals recover scalar reference");
 check((controller.nominal_gains().kx+35.*J0).norm()<1.e-13,"equal diagonals recover scalar nominal gain");
 // Percentage is entrywise, with absolute tolerances for zero/near-zero entries.
 Matrix3d tolerance=Matrix3d::Constant(1.e-5);const Matrix3d envelope=.1*J0.cwiseAbs()+tolerance;
 const double epsilon=entrywiseInertiaBound(J0,10.,tolerance);
 for(int n=0;n<100;++n){Matrix3d perturbation;
  for(int i=0;i<3;++i)for(int j=i;j<3;++j)perturbation(i,j)=perturbation(j,i)=d(rng)*envelope(i,j);
  check(SelfAdjointEigenSolver<Matrix3d>(perturbation).eigenvalues().cwiseAbs().maxCoeff()<=epsilon+1.e-14,"entrywise envelope conservatively bounds spectral perturbations");}
 Matrix3d diagonal=J0.diagonal().asDiagonal();tolerance.setZero();tolerance(0,1)=tolerance(1,0)=.001;
 check(entrywiseInertiaBound(diagonal,0.,tolerance)>.00099,"absolute tolerance permits uncertain nominal zero entries");
 for(int bad=0;bad<4;++bad){Matrix3d t=Matrix3d::Zero();double percent=10.;
  if(bad==0)t(0,1)=.001;if(bad==1)t(0,0)=-.1;if(bad==2)percent=-1.;if(bad==3)t(0,0)=std::numeric_limits<double>::quiet_NaN();
  caught=false;try{entrywiseInertiaBound(J0,percent,t);}catch(const std::invalid_argument&){caught=true;}check(caught,"invalid entrywise declaration rejected");}
 nlohmann::json a={{"reference_decay",{35.,30.,5.5}},{"reference_attitude_gain",10.},{"attitude_torque_gain",.1061757},
  {"adaptation_rates",{.1,.001,.01}},{"projection_inner",{.25,.007,.1}},{"projection_outer",{.4,.011,.15}},
  {"leakage",{0.,0.,0.}},{"feature_scales",{1.,1.,1.,1.,1.,1.,1.,1.,1.,1.}},{"deadzone_start",0.},{"deadzone_end",0.},
  {"inertia_uncertainty",{{"entrywise_percent",10.},{"absolute_tolerance_kg_m2",{{0.,0.,0.},{0.,0.,0.},{0.,0.,0.}}}}}};
 nlohmann::json settings={{"rotational_design","direct_mrac_v1"},{"DIRECT_MRAC",a}};
 controller.configureFromJson(settings,J0);check(controller.config().reference_decay.isApprox(cfg.reference_decay),"three diagonal JSON values read");
 for(int bad=0;bad<6;++bad){auto invalid=settings;
  if(bad==0)invalid["DIRECT_MRAC"]["inertia_uncertainty"]["entrywise_percent"]=nullptr;
  if(bad==1)invalid["DIRECT_MRAC"].erase("inertia_uncertainty");
  if(bad==2)invalid["DIRECT_MRAC"]["reference_decay"]={1.,2.};
  if(bad==3)invalid["DIRECT_MRAC"]["inertia_uncertainty"]["absolute_tolerance_kg_m2"]={{0.,0.},{0.,0.}};
  if(bad==4)invalid["DIRECT_MRAC"]["inertia_uncertainty"]["entrywise_percent"]=100.;
  if(bad==5)invalid["DIRECT_MRAC"]["reference_decay"]={1.,0.,3.};
  caught=false;try{controller.configureFromJson(invalid,J0);}catch(const std::exception&){caught=true;}check(caught,"incomplete or inconsistent preflight JSON rejected");}
 settings["DIRECT_MRAC"]["reference_decay"]=35.;controller.configureFromJson(settings,J0);
 check(controller.config().reference_decay.isApprox(Vector3d::Constant(35.)),"scalar JSON compatibility still requires explicit uncertainty declaration");
 std::cout<<"PASS direct MRAC matching, Lyapunov and integration: "<<checks<<" checks\n";
}catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<"\n";return 1;}}
