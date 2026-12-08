// SPDX-License-Identifier: BSD-3-Clause
// Direct MRAC rotational-only validation; actual J is plant/test data only.
#include "direct_geometric_mrac.hpp"
#include <Eigen/Geometry>
#include <iostream>
#include <iomanip>
#include <vector>
using namespace Eigen;using namespace _direct_mrac_;
using FullState=Matrix<double,58,1>;using Vector9=Matrix<double,9,1>;using Vector30=Matrix<double,30,1>;
static Matrix3d rotation(double r,double p,double y){return (AngleAxisd(y,Vector3d::UnitZ())*AngleAxisd(p,Vector3d::UnitY())*AngleAxisd(r,Vector3d::UnitX())).toRotationMatrix();}
struct Case{const char* name;Matrix3d initial;Vector3d rate;bool moving=false,features=false,sampled=false,saturated=false,half_turn=false,frozen=false;double duration=30.,bias_scale=1.;};
int main(){try{
 Matrix3d J0;J0<<.00677586,.00000121,.00000914,.00000121,.00639639,.00000215,.00000914,.00000215,.01061757;
 Matrix3d relative;relative<<.04,.035,-.04,.035,-.03,.015,-.04,.015,.02;
 const Matrix3d J=J0+J0.cwiseAbs().cwiseProduct(relative),inv=J.inverse();
 Config cfg;cfg.reference_decay<<35.,30.,5.5;cfg.inertia_uncertainty_norm_bound=entrywiseInertiaBound(J0,10.,Matrix3d::Zero());cfg.reference_attitude_gain=10.;cfg.attitude_torque_gain=.1061757;
 cfg.adaptation_rates<<.1,.001,.01;cfg.projection_inner<<.5*35*J0.norm(),.5*J0.norm(),.1;cfg.projection_outer=1.5*cfg.projection_inner;
 const Matrix3d D=cfg.reference_decay.asDiagonal();
 Controller ctl;ctl.configure(cfg,J0);
 if(((J-J0).cwiseAbs().array()>.1*J0.cwiseAbs().array()).any())throw std::runtime_error("test inertia exceeds entrywise guarantee");
 if((J-J0).norm()>cfg.inertia_uncertainty_norm_bound)throw std::runtime_error("test inertia exceeds certified spectral bound");
 std::vector<Case> cases={{"yaw_90",rotation(0,0,M_PI/2),Vector3d::Zero()},
 {"yaw_minus_170",rotation(0,0,-170*M_PI/180.),Vector3d::Zero()},
 {"yaw_179",rotation(0,0,179*M_PI/180.),Vector3d::Zero()},
 {"yaw_181",rotation(0,0,181*M_PI/180.),Vector3d::Zero()},
 {"coupled_with_rate",rotation(.5,-.4,2.5),Vector3d(.3,-.2,.4)},
 {"moving_reference",rotation(.4,-.3,1.5),Vector3d(.1,-.2,.3),true},
 {"matched_features",rotation(.4,-.3,1.5),Vector3d(.1,-.2,.3),true,true},
 {"sampled_2ms",rotation(.5,-.4,2.5),Vector3d(.3,-.2,.4),false,false,true},
 {"torque_box_stress",rotation(.5,-.4,2.5),Vector3d(.3,-.2,.4),false,false,false,true},
 {"exact_yaw_180",Vector3d(-1.,-1.,1.).asDiagonal(),Vector3d::Zero(),false,false,false,false,true},
 {"bias_adaptive",Matrix3d::Identity(),Vector3d::Zero(),false,false,false,false,false,false,120.,15.},
 {"bias_frozen",Matrix3d::Identity(),Vector3d::Zero(),false,false,false,false,false,true,120.,15.}};
 std::cout<<"case,duration_s,final_attitude_error_rad,final_rate_error,kx_offset_norm,kr_offset_norm,theta_offset_norm,peak_requested_torque_Nm,max_energy_step,saturated_steps\n"<<std::setprecision(10);
 double adaptive_bias_error=0.,frozen_bias_error=0.;
 for(const auto& test:cases){
  ctl.configure(cfg,J0);FullState x=FullState::Zero();x.head<4>()=Quaterniond(test.initial).coeffs();x.segment<3>(4)=test.rate;x.segment<3>(7)=test.rate;
  Gains ideal;ideal.kx=-D*J;ideal.kr=J;ideal.theta=nominalGyroGains(J,cfg.feature_scales);
  if(!test.half_turn)ideal.theta.row(9)=test.bias_scale*RowVector3d(.001,-.0015,.001);
  ideal.theta.block<3,3>(6,0)=Vector3d(.0007,-.0004,.0005).asDiagonal();
  const auto& base=ctl.nominal_gains();
  if((ideal.kx-base.kx).norm()>cfg.projection_inner(0)||(ideal.kr-base.kr).norm()>cfg.projection_inner(1)||(ideal.theta-base.theta).norm()>cfg.projection_inner(2))throw std::runtime_error("test matching gains outside inner bounds");
  const auto read=[](const FullState& s){State st;st.reference_rate=s.segment<3>(7);st.delta_kx=Map<const Matrix3d>(s.data()+10);st.delta_kr=Map<const Matrix3d>(s.data()+19);st.delta_theta=Map<const Theta>(s.data()+28);return st;};
  const auto input=[&](const FullState& s,double t){Input in;const Matrix3d R=Quaterniond(Vector4d(s.head<4>())).normalized().toRotationMatrix();
   const Matrix3d Rd=test.moving?rotation(.15,-.2,.4*t):Matrix3d::Identity();in.Q=Rd.transpose()*R;in.weights<<2.,2.4,3.5;in.omega=s.segment<3>(4);
   if(test.moving){in.desired_rate=R.transpose()*Vector3d(0,0,.4);in.desired_rate_dot=-in.omega.cross(in.desired_rate);}
   if(test.features)in.matched_features<<std::sin(.5*t),std::cos(.3*t),1.+.2*std::sin(.4*t);return in;};
  const auto energy=[&](const FullState& s,double t){const Input in=input(s,t);const State st=read(s);const Gains gain=ctl.gains(st);
   return cfg.attitude_torque_gain*(in.weights.asDiagonal()*(Matrix3d::Identity()-in.Q)).trace()+
    .5*cfg.attitude_torque_gain/cfg.reference_attitude_gain*(st.reference_rate-in.desired_rate).squaredNorm()+
    .5*(in.omega-st.reference_rate).dot(J*(in.omega-st.reference_rate))+
    .5*(gain.kx-ideal.kx).squaredNorm()/cfg.adaptation_rates(0)+.5*(gain.kr-ideal.kr).squaredNorm()/cfg.adaptation_rates(1)+.5*(gain.theta-ideal.theta).squaredNorm()/cfg.adaptation_rates(2);};
  const auto rhs=[&](const FullState& s,double t,const Vector3d* held){const auto in=input(s,t);const auto out=ctl.evaluate(read(s),in);FullState f=FullState::Zero();
   Vector3d tau=held?*held:out.torque;if(test.saturated)tau=tau.cwiseMax(-.08).cwiseMin(.08);
   const Quaterniond q=Quaterniond(Vector4d(s.head<4>())).normalized();f.head<4>()=.5*(q*Quaterniond(0,in.omega.x(),in.omega.y(),in.omega.z())).coeffs();
   const Vector3d residual=ideal.theta.bottomRows<4>().transpose()*out.regressor.tail<4>();
   f.segment<3>(4)=inv*(tau-in.omega.cross(J*in.omega)+residual);
   if(!held){f.segment<3>(7)=out.reference_dot;if(!test.frozen){f.segment<9>(10)=Map<const Vector9>(out.kx_dot.data());f.segment<9>(19)=Map<const Vector9>(out.kr_dot.data());f.tail<30>()=Map<const Vector30>(out.theta_dot.data());}}return f;};
  if(test.sampled)ctl.reset(test.rate);const double dt=.002;const int steps=static_cast<int>(test.duration/dt);
  double prior=energy(x,0.),peak=0.,max_increase=0.;int clipped=0;
  for(int n=0;n<steps;++n){const double t=n*dt;const auto in=input(x,t);const auto out=test.sampled?ctl.command(in):ctl.evaluate(read(x),in);
   peak=std::max(peak,out.torque.cwiseAbs().maxCoeff());if(test.saturated&&(out.torque.array().abs()>.08).any())++clipped;
   const Vector3d held=out.torque;const Vector3d* hold=test.sampled?&held:nullptr;
   const FullState a=rhs(x,t,hold),b=rhs(x+.5*dt*a,t+.5*dt,hold),c=rhs(x+.5*dt*b,t+.5*dt,hold),d=rhs(x+dt*c,t+dt,hold);
   x+=dt/6.*(a+2.*b+2.*c+d);x.head<4>().normalize();
   if(test.sampled){ctl.advance(dt);const auto& st=ctl.state();x.segment<3>(7)=st.reference_rate;x.segment<9>(10)=Map<const Vector9>(st.delta_kx.data());x.segment<9>(19)=Map<const Vector9>(st.delta_kr.data());x.tail<30>()=Map<const Vector30>(st.delta_theta.data());}
   if(!x.allFinite())throw std::runtime_error("nonfinite direct MRAC simulation");const auto st=read(x);
   if(st.delta_kx.norm()>cfg.projection_outer(0)+1.e-5||st.delta_kr.norm()>cfg.projection_outer(1)+1.e-5||st.delta_theta.norm()>cfg.projection_outer(2)+1.e-5)throw std::runtime_error("direct gain bound exceeded");
   const double V=energy(x,t+dt);max_increase=std::max(max_increase,V-prior);prior=V;
  }
  const auto in=input(x,test.duration);const auto st=read(x);const double angle=std::acos(std::clamp((in.Q.trace()-1.)/2.,-1.,1.));const double rate=(in.omega-in.desired_rate).norm();
  std::cout<<test.name<<","<<test.duration<<","<<angle<<","<<rate<<","<<st.delta_kx.norm()<<","<<st.delta_kr.norm()<<","<<st.delta_theta.norm()<<","<<peak<<","<<max_increase<<","<<clipped<<"\n";
  if(test.half_turn){if(std::abs(angle-M_PI)>1.e-12)throw std::runtime_error("YAW-06 half-turn changed unexpectedly");}
  else if(!test.saturated&&!test.frozen&&(angle>.01||rate>.01))throw std::runtime_error("direct MRAC convergence criterion failed");
  if(!test.sampled&&!test.saturated&&!test.frozen&&max_increase>1.e-7)throw std::runtime_error("direct MRAC joint energy increase");
  if(std::string(test.name)=="bias_adaptive")adaptive_bias_error=angle;if(test.frozen)frozen_bias_error=angle;
 }
 if(!(adaptive_bias_error<.5*frozen_bias_error))throw std::runtime_error("adaptive gain updates did not improve matched-bias rejection");
}catch(const std::exception&e){std::cerr<<"FAIL: "<<e.what()<<"\n";return 1;}}
