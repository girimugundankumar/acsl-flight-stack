// SPDX-License-Identifier: BSD-3-Clause
#include "attitude_commands.hpp"
#include <Eigen/Geometry>
#include <random>
#include <iostream>
#include <stdexcept>
#include <limits>
using namespace Eigen;
static unsigned checks=0;
static void check(bool v,const char* message) { ++checks; if(!v) throw std::runtime_error(message); }
static Matrix3d rotation(double r,double p,double y) {
    return (AngleAxisd(y,Vector3d::UnitZ())*AngleAxisd(p,Vector3d::UnitY())*AngleAxisd(r,Vector3d::UnitX())).toRotationMatrix();
}
int main() {
 try {
    std::mt19937 rng(508); std::uniform_real_distribution<double> d(-1.,1.);
    for(int i=0;i<2000;++i) {
        const Vector3d omega(d(rng),d(rng),d(rng)), acceleration(d(rng),d(rng),d(rng));
        Matrix3d a; for(int j=0;j<9;++j) a.data()[j]=d(rng);
        const Matrix3d J=.01*(a.transpose()*a+Matrix3d::Identity());
        const Vector3d torque=_attitude_commands_::bodyRateFeedforward(J,omega,acceleration);
        const Vector3d recovered=J.ldlt().solve(torque-omega.cross(J*omega));
        check((recovered-acceleration).norm()<1.e-12,"rigid-body acceleration balance");
        const double roll=1.2*d(rng),pitch=1.2*d(rng),yaw=8.*d(rng),thrust=1.+100.*std::abs(d(rng));
        const Vector3d force=-thrust*rotation(roll,pitch,yaw).col(2);
        const auto c=_attitude_commands_::forceToEuler(force,yaw,0.,0.);
        check(std::abs(c.roll-roll)<1.e-12,"roll recovered from force and desired yaw");
        check(std::abs(c.pitch-pitch)<1.e-12,"pitch recovered from force and desired yaw");
        check((-c.thrust*rotation(c.roll,c.pitch,yaw).col(2)-force).norm()<1.e-10,"force reconstructed");
        const auto wrapped=_attitude_commands_::forceToEuler(force,yaw+2.*M_PI,0.,0.);
        check(std::abs(c.roll-wrapped.roll)+std::abs(c.pitch-wrapped.pitch)<1.e-12,"yaw wrap invariant");
    }
    // Independent centered-difference check of the moving-body derivative.
    for(int i=0;i<500;++i) {
        const Matrix3d R=rotation(d(rng),d(rng),d(rng)), Rd=rotation(d(rng),d(rng),d(rng));
        const Vector3d w(d(rng),d(rng),d(rng)), W(d(rng),d(rng),d(rng)), A(d(rng),d(rng),d(rng));
        const auto exp=[](const Vector3d& x) -> Matrix3d { const double n=x.norm(); return n>0.?AngleAxisd(n,x/n).toRotationMatrix():Matrix3d::Identity(); };
        const auto v=[&](double t) -> Vector3d { return (R*exp(t*w)).transpose()*(Rd*exp(t*W+.5*t*t*A))*(W+t*A); };
        const Vector3d expected=-w.cross(R.transpose()*Rd*W)+R.transpose()*Rd*A;
        check(((v(1.e-6)-v(-1.e-6))/(2.e-6)-expected).norm()<1.e-8,"transported-rate component derivative");
    }
    // Independent finite-difference checks of the potential, rather than
    // comparing two implementations of the same gradient formula.
    for(int i=0;i<2000;++i) {
        const Matrix3d Q=rotation(3.*d(rng),3.*d(rng),3.*d(rng));
        const Vector3d weights(1.+std::abs(d(rng)),2.+std::abs(d(rng)),4.+std::abs(d(rng)));
        const Matrix3d G=weights.asDiagonal();
        const Vector3d direction(d(rng),d(rng),d(rng));
        const Vector3d eR=_attitude_commands_::weightedAttitudeErrorBody(Q,weights);
        const auto potential=[&](const Matrix3d& A){return (G*(Matrix3d::Identity()-A)).trace();};
        const double eps=1.e-6;
        const Matrix3d step=AngleAxisd(eps*direction.norm(),direction.normalized()).toRotationMatrix();
        const double numerical=(potential(Q*step)-potential(Q*step.transpose()))/(2.*eps);
        check(std::abs(numerical-eR.dot(direction))<1.e-8,"body gradient matches potential derivative");
        Vector3d left=Vector3d::Zero();
        for(int axis=0;axis<3;++axis) left+=weights(axis)*Vector3d::Unit(axis).cross(Q.col(axis));
        check((eR-Q.transpose()*left).norm()<1.e-12,"desired-frame error transported to body");
        const Matrix3d S=rotation(d(rng),d(rng),d(rng)), Rd=rotation(d(rng),d(rng),d(rng));
        check((_attitude_commands_::weightedAttitudeErrorBody((S*Rd).transpose()*(S*Rd*Q),weights)-eR).norm()<1.e-12,"world-frame rotation invariance");
        const Vector3d isotropic=_attitude_commands_::weightedAttitudeErrorBody(Q,Vector3d::Constant(2.));
        check((isotropic-Vector3d(2.*(Q(2,1)-Q(1,2)),2.*(Q(0,2)-Q(2,0)),2.*(Q(1,0)-Q(0,1)))).norm()<1.e-12,"isotropic normalization unchanged");
    }
    // A nonprincipal half turn distinguishes the old and corrected gradients:
    // with unequal weights they are nonzero and point in opposite directions.
    {
        const Vector3d axis=Vector3d::Ones().normalized(),weights(2.,2.4,3.5);
        const Matrix3d Q=2.*axis*axis.transpose()-Matrix3d::Identity();
        const Vector3d eR=_attitude_commands_::weightedAttitudeErrorBody(Q,weights);
        Vector3d old=Vector3d::Zero();
        for(int i=0;i<3;++i) old+=weights(i)*Vector3d::Unit(i).cross(Q.col(i));
        check(eR.norm()>.5,"nonprincipal half turn has nonzero weighted gradient");
        check((old+eR).norm()<1.e-12,"old error opposes body gradient at nonprincipal half turn");
        check(eR.dot(-old)>0.&&eR.dot(-eR)<0.,"gradient-flow descent sign corrected");
    }
    auto c=_attitude_commands_::forceToEuler(Vector3d::Zero(),.4,.2,-.3);
    check(c.thrust==0.&&c.roll==.2&&c.pitch==-.3,"zero thrust holds tilt");
    c=_attitude_commands_::forceToEuler(Vector3d(1.e-12,0,0),0.,.2,-.3);
    check(c.roll==.2&&c.pitch==-.3&&std::isfinite(c.thrust),"near-zero force finite");
    c=_attitude_commands_::forceToEuler(Vector3d(0.,10.,0.),0.,.2,-.3);
    check(std::abs(c.roll-M_PI/2)<1.e-12&&c.pitch==-.3,"lateral force holds undetermined pitch");
    c=_attitude_commands_::forceToEuler(Vector3d::Zero(),0.,std::numeric_limits<double>::quiet_NaN(),0.);
    check(c.roll==0.,"nonfinite saved tilt fallback");
    // The previous body-force inversion fails even at a correctly tilted state.
    const double pitch=20.*M_PI/180.;
    Vector3d force=-20.*rotation(0.,pitch,0.).col(2);
    Vector3d old_body=rotation(0.,pitch,0.).transpose()*force;
    const double old_pitch=std::atan2(-old_body.x(),-old_body.z());
    c=_attitude_commands_::forceToEuler(force,0.,0.,0.);
    check(std::abs(old_pitch)<1.e-12&&std::abs(c.pitch-pitch)<1.e-12,"old tilt counterexample reproduced and corrected");
    std::cout<<"PASS attitude command math: "<<checks<<" checks\n";
 }catch(const std::exception& e){ std::cerr<<"FAIL: "<<e.what()<<"\n";return 1; }
}
