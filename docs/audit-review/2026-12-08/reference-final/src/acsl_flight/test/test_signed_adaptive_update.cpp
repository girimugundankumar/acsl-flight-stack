// SPDX-License-Identifier: BSD-3-Clause
#include "signed_adaptive_update.hpp"
#include <Eigen/Cholesky>
#include <random>
#include <iostream>
#include <stdexcept>
using namespace Eigen;
using namespace _adaptive_laws_;
int main() {
  unsigned checks=0;
  const auto check=[&](bool ok,const char* msg){++checks;if(!ok)throw std::runtime_error(msg);};
  try {
    std::mt19937 rng(605);std::uniform_real_distribution<double> d(-1.,1.);
    for(int n=0;n<1000;++n) {
      Matrix<double,6,6> A;Matrix<double,6,3> K;Vector<double,6> phi;
      RowVector3d q;
      for(auto* m:{&A}) for(int i=0;i<m->size();++i)m->data()[i]=d(rng);
      for(int i=0;i<K.size();++i)K.data()[i]=d(rng);
      for(int i=0;i<phi.size();++i)phi(i)=d(rng);
      for(int i=0;i<3;++i)q(i)=d(rng);
      const Matrix<double,6,6> Gamma=A.transpose()*A+Matrix<double,6,6>::Identity();
      const double gate=.1+.9*std::abs(d(rng)),sigma=.5;
      for(const auto sign:{ParameterControlSign::Additive,ParameterControlSign::Subtractive}) {
        const double control_sign=sign==ParameterControlSign::Additive?1.:-1.;
        const auto gradient=signedDeadZoneEMod(Gamma,1.,phi,q,0.,K,sign);
        // Cancellation in the scalar-input-effectiveness Lyapunov pairing.
        const double state_cross=control_sign*(phi.transpose()*K*q.transpose())(0);
        const double parameter_cross=(K.array()*Gamma.ldlt().solve(gradient).array()).sum();
        check(std::abs(state_cross+parameter_cross)<1.e-10,"gradient cancels parameter cross term");
        const auto leak=signedDeadZoneEMod(Gamma,gate,Vector<double,6>::Zero(),q,sigma,K,sign);
        const double energy=(K.array()*Gamma.ldlt().solve(leak).array()).sum();
        check(std::abs(energy+gate*sigma*q.norm()*K.squaredNorm())<1.e-10,"leakage dissipates parameter energy for either control sign");
        check(signedDeadZoneEMod(Gamma,0.,phi,q,sigma,K,sign).isZero(),"dead zone freezes gradient and leakage");
        check(signedDeadZoneEMod(Gamma,gate,phi,RowVector3d::Zero(),sigma,K,sign).isZero(),"zero adaptive signal freezes update");
        const auto direction=sign==ParameterControlSign::Additive?AdaptiveGradientDirection::Negative:AdaptiveGradientDirection::Positive;
        check((gradientDeadZoneEMod(Gamma,gate,phi,q,sigma,K,direction)-signedDeadZoneEMod(Gamma,gate,phi,q,sigma,K,sign)).norm()<1.e-12,"explicit gradient API preserves sign and damping");
        const auto full=signedDeadZoneEMod(Gamma,gate,phi,q,sigma,K,sign);
        check((full-gate*gradient-leak).norm()<1.e-10,"gate acts on complete update");
      }
      auto owned=signedDeadZoneEMod(2.*Gamma,gate,phi+phi,q,sigma,K+K,ParameterControlSign::Subtractive);
      const Matrix<double,6,3> snapshot=owned;
      K.setZero();phi.setZero();q.setZero();
      check((owned-snapshot).isZero(),"result owns evaluated expression data");
    }
    std::cout<<"PASS signed adaptive update: "<<checks<<" checks\n";
  } catch(const std::exception& e){std::cerr<<"FAIL: "<<e.what()<<"\n";return 1;}
}
