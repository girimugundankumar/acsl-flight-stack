// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include "attitude_commands.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <limits>

// Direct controller-gain MRAC. No online plant/inertia estimate is formed.
// See docs/Direct-Geometric-MRAC.md for matching, projection and proof conditions.
namespace _direct_mrac_ {
using Vector10=Eigen::Matrix<double,10,1>;
using Theta=Eigen::Matrix<double,10,3>;
struct Config {
    Eigen::Vector3d reference_decay=Eigen::Vector3d::Zero(); // positive diagonal of -A_ref [1/s]
    double reference_attitude_gain=0.,attitude_torque_gain=0.;
    // Offline declared absolute spectral-norm bound [kg m^2], never adapted.
    double inertia_uncertainty_norm_bound=std::numeric_limits<double>::quiet_NaN();
    Eigen::Vector3d adaptation_rates=Eigen::Vector3d::Zero(); // scalar per block
    Eigen::Vector3d projection_inner=Eigen::Vector3d::Zero(); // offset Frobenius balls
    Eigen::Vector3d projection_outer=Eigen::Vector3d::Zero();
    Eigen::Vector3d leakage=Eigen::Vector3d::Zero(); // about nominal controller gains
    Vector10 feature_scales=Vector10::Ones();
    double deadzone_start=0.,deadzone_end=0.;
};
struct State {
    Eigen::Vector3d reference_rate=Eigen::Vector3d::Zero();
    Eigen::Matrix3d delta_kx=Eigen::Matrix3d::Zero(),delta_kr=Eigen::Matrix3d::Zero();
    Theta delta_theta=Theta::Zero();
};
struct Gains {Eigen::Matrix3d kx,kr;Theta theta;};
struct ReferenceCertificate {
    double inertia_lower_bound=0.,nominal_damping_min=0.,damping_lower_bound=0.;
    Eigen::Vector3d inertia_gain_offset_bounds=Eigen::Vector3d::Zero();
    double remaining_theta_budget=0.; // additional matched coefficients still need an offline bound
};
// Entrywise guarantee: |J-J0| <= percent/100 * |J0| + absolute_tolerance.
// For a symmetric nonnegative envelope W, ||J-J0||_2 <= ||W||_2.
inline double entrywiseInertiaBound(const Eigen::Matrix3d& J0,double percent,
                                   const Eigen::Matrix3d& absolute_tolerance) {
    if(!std::isfinite(percent)||percent<0.||!J0.allFinite()||!J0.isApprox(J0.transpose(),1.e-12)||
       !absolute_tolerance.allFinite()||(absolute_tolerance.array()<0.).any()||
       !absolute_tolerance.isApprox(absolute_tolerance.transpose(),1.e-12))
        throw std::invalid_argument("Invalid entrywise inertia percentage or absolute tolerance matrix");
    const Eigen::Matrix3d envelope=(percent/100.)*J0.cwiseAbs()+absolute_tolerance;
    if(!envelope.allFinite())throw std::invalid_argument("Nonfinite inertia uncertainty envelope");
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(envelope);
    if(solver.info()!=Eigen::Success)throw std::invalid_argument("Inertia uncertainty eigensolver failed");
    return solver.eigenvalues().cwiseAbs().maxCoeff();
}
struct Input {
    Eigen::Matrix3d Q=Eigen::Matrix3d::Identity();
    Eigen::Vector3d weights=Eigen::Vector3d::Ones(),omega=Eigen::Vector3d::Zero();
    Eigen::Vector3d desired_rate=Eigen::Vector3d::Zero(),desired_rate_dot=Eigen::Vector3d::Zero();
    Eigen::Vector3d nominal_aero_moment=Eigen::Vector3d::Zero();
    Eigen::Vector3d matched_features=Eigen::Vector3d::Zero();
};
struct Output {
    Eigen::Vector3d gradient,rate_error,reference_error,reference_command,reference_dot;
    Eigen::Vector3d baseline,adaptive,torque;
    Eigen::Matrix3d kx_dot,kr_dot;Theta theta_dot;Vector10 regressor;
    Eigen::Vector3i projection_active=Eigen::Vector3i::Zero();
    double gate=1.;
};
// Coefficients of -omega x (J0 omega) used ONCE for nominal controller gains.
// Rows: p^2,q^2,r^2,qr,pr,pq,three supplied features,constant bias.
inline Theta nominalGyroGains(const Eigen::Matrix3d& J0,const Vector10& scales) {
    Theta theta=Theta::Zero();
    for(int i=0;i<3;++i) {
        const Eigen::Vector3d axis=Eigen::Vector3d::Unit(i);
        theta.row(i)=(-axis.cross(J0*axis)).transpose()*scales(i);
    }
    const int left[3]={1,0,0},right[3]={2,2,1};
    for(int k=0;k<3;++k) {
        const Eigen::Vector3d a=Eigen::Vector3d::Unit(left[k]),b=Eigen::Vector3d::Unit(right[k]);
        theta.row(k+3)=(-a.cross(J0*b)-b.cross(J0*a)).transpose()*scales(k+3);
    }
    return theta;
}
inline Vector10 features(const Input& in,const Vector10& scales) {
    const double p=in.omega.x(),q=in.omega.y(),r=in.omega.z();
    Vector10 phi;phi<<p*p,q*q,r*r,q*r,p*r,p*q,in.matched_features,1.;
    return phi.cwiseQuotient(scales);
}
template<class Matrix>
inline Matrix projectGainDerivative(const Matrix& offset,const Matrix& update,
                                     double inner,double outer,bool& active) {
    const double norm2=offset.squaredNorm();
    const double h=(norm2-inner*inner)/(outer*outer-inner*inner);
    const double outward=(offset.array()*update.array()).sum();
    active=h>0. && outward>0.;
    if(active)return (update-h*offset*(outward/norm2)).eval();
    return update;
}
class Controller {
public:
    bool enabled() const{return enabled_;}
    bool initialized() const{return initialized_;}
    const Config& config() const{return config_;}
    const State& state() const{return state_;}
    const Gains& nominal_gains() const{return nominal_;}
    const ReferenceCertificate& certificate() const{return certificate_;}
    bool discrete_projection_active() const{return discrete_projection_active_;}
    Gains gains(const State& state) const {
        return {nominal_.kx+state.delta_kx,nominal_.kr+state.delta_kr,nominal_.theta+state.delta_theta};
    }
    void configure(const Config& c,const Eigen::Matrix3d& J0) {
        const auto positive=[](double v){return std::isfinite(v)&&v>0.;};
        if(!c.reference_decay.allFinite()||(c.reference_decay.array()<=0.).any()||
           !std::isfinite(c.inertia_uncertainty_norm_bound)||c.inertia_uncertainty_norm_bound<0.||
           !positive(c.reference_attitude_gain)||!positive(c.attitude_torque_gain)||
           !c.adaptation_rates.allFinite()||(c.adaptation_rates.array()<=0.).any()||
           !c.projection_inner.allFinite()||!c.projection_outer.allFinite()||
           (c.projection_inner.array()<=0.).any()||(c.projection_outer.array()<=c.projection_inner.array()).any()||
           !c.leakage.allFinite()||(c.leakage.array()<0.).any()||
           !c.feature_scales.allFinite()||(c.feature_scales.array()<=0.).any()||
           !std::isfinite(c.deadzone_start)||!std::isfinite(c.deadzone_end)||c.deadzone_start<0.||
           c.deadzone_end<c.deadzone_start||(c.deadzone_end==c.deadzone_start&&c.deadzone_end!=0.)||
           !J0.allFinite()||!J0.isApprox(J0.transpose(),1.e-12))
            throw std::invalid_argument("Invalid direct_mrac_v1 configuration");
        for(int i=0;i<3;++i) {
            const double width=c.projection_outer(i)*c.projection_outer(i)-c.projection_inner(i)*c.projection_inner(i);
            if(!positive(width))throw std::invalid_argument("Invalid direct MRAC projection width");
        }
        if(Eigen::LLT<Eigen::Matrix3d>(J0).info()!=Eigen::Success)
            throw std::invalid_argument("Nominal inertia for gain initialization must be SPD");
        const Eigen::Matrix3d D=c.reference_decay.asDiagonal();
        const Eigen::Matrix3d damping=(J0*D+D*J0)/2.;
        if(!damping.allFinite())throw std::invalid_argument("Nonfinite nominal reference damping");
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> jsolver(J0),dsolver(damping);
        if(jsolver.info()!=Eigen::Success||dsolver.info()!=Eigen::Success)
            throw std::invalid_argument("Reference certificate eigensolver failed");
        const double epsilon=c.inertia_uncertainty_norm_bound,dmax=c.reference_decay.maxCoeff();
        const double numerical_margin=64.*std::numeric_limits<double>::epsilon()*J0.norm();
        ReferenceCertificate certificate;
        certificate.inertia_lower_bound=jsolver.eigenvalues().minCoeff()-epsilon;
        certificate.nominal_damping_min=dsolver.eigenvalues().minCoeff();
        certificate.damping_lower_bound=certificate.nominal_damping_min-epsilon*dmax;
        if(!(certificate.inertia_lower_bound>numerical_margin))
            throw std::invalid_argument("Offline inertia check failed: uncertainty ball is not uniformly SPD");
        if(!(certificate.damping_lower_bound>numerical_margin*dmax))
            throw std::invalid_argument("Offline reference check failed: sym(J0 D) margin does not exceed epsilon*max(D)");
        // Conservative Frobenius bound for the linear map from symmetric inertia
        // perturbations to the six gyroscopic coefficient rows. Scales matter.
        double gyro_map_norm2=0.;
        for(int i=0;i<3;++i)for(int j=i;j<3;++j){
            Eigen::Matrix3d basis=Eigen::Matrix3d::Zero();
            basis(i,j)=i==j?1.:1./std::sqrt(2.);basis(j,i)=basis(i,j);
            gyro_map_norm2+=nominalGyroGains(basis,c.feature_scales).squaredNorm();
        }
        certificate.inertia_gain_offset_bounds<<c.reference_decay.norm()*epsilon,
            std::sqrt(3.)*epsilon,std::sqrt(3.*gyro_map_norm2)*epsilon;
        if(!certificate.inertia_gain_offset_bounds.allFinite()||
           (certificate.inertia_gain_offset_bounds.array()>c.projection_inner.array()).any())
            throw std::invalid_argument("Offline gain check failed: inner projection radii do not contain inertia-induced ideal gain bounds");
        certificate.remaining_theta_budget=c.projection_inner(2)-certificate.inertia_gain_offset_bounds(2);
        config_=c;
        certificate_=certificate;
        // Initial controller gains, not a maintained/estimated plant model.
        // Kx0^T = -J0 D, hence Kx0 = -D J0 (matrix order is essential).
        nominal_.kx=-D*J0;nominal_.kr=J0;
        nominal_.theta=nominalGyroGains(J0,c.feature_scales);
        enabled_=true;initialized_=false;has_input_=false;state_=State{};
        discrete_projection_active_=false;
    }
    template<class Json>
    void configureFromJson(const Json& j,const Eigen::Matrix3d& J0) {
        const std::string mode=j.value("rotational_design",std::string("legacy"));
        if(mode=="legacy"){enabled_=false;initialized_=false;has_input_=false;return;}
        if(mode!="direct_mrac_v1")throw std::invalid_argument("Unsupported rotational_design: use direct_mrac_v1 or legacy");
        const auto& a=j.at("DIRECT_MRAC");Config c;
        const auto& decay=a.at("reference_decay");
        if(decay.is_number())c.reference_decay.setConstant(decay.template get<double>());
        else {
            if(!decay.is_array()||decay.size()!=3)throw std::invalid_argument("reference_decay requires three positive diagonal entries");
            for(int i=0;i<3;++i)c.reference_decay(i)=decay.at(i).template get<double>();
        }
        if(!a.contains("inertia_uncertainty")||a.at("inertia_uncertainty").at("entrywise_percent").is_null())
            throw std::invalid_argument("Set DIRECT_MRAC.inertia_uncertainty.entrywise_percent before flight; no uncertainty bound is assumed");
        const auto& uncertainty=a.at("inertia_uncertainty");
        const auto& tolerance=uncertainty.at("absolute_tolerance_kg_m2");
        if(!tolerance.is_array()||tolerance.size()!=3)throw std::invalid_argument("Absolute inertia tolerance must be a symmetric 3x3 matrix");
        Eigen::Matrix3d absolute_tolerance;
        for(int i=0;i<3;++i){
            if(!tolerance.at(i).is_array()||tolerance.at(i).size()!=3)throw std::invalid_argument("Absolute inertia tolerance must be a symmetric 3x3 matrix");
            for(int k=0;k<3;++k)absolute_tolerance(i,k)=tolerance.at(i).at(k).template get<double>();
        }
        c.inertia_uncertainty_norm_bound=entrywiseInertiaBound(J0,uncertainty.at("entrywise_percent").template get<double>(),absolute_tolerance);
        c.reference_attitude_gain=a.at("reference_attitude_gain").template get<double>();
        c.attitude_torque_gain=a.at("attitude_torque_gain").template get<double>();
        const auto read3=[&](const char* name,Eigen::Vector3d& target){
            const auto& v=a.at(name);if(v.size()!=3)throw std::invalid_argument("Expected three direct MRAC block values");
            for(int i=0;i<3;++i)target(i)=v.at(i).template get<double>();
        };
        read3("adaptation_rates",c.adaptation_rates);read3("projection_inner",c.projection_inner);
        read3("projection_outer",c.projection_outer);read3("leakage",c.leakage);
        if(a.at("feature_scales").size()!=10)throw std::invalid_argument("Expected ten feature scales");
        for(int i=0;i<10;++i)c.feature_scales(i)=a.at("feature_scales").at(i).template get<double>();
        c.deadzone_start=a.at("deadzone_start").template get<double>();c.deadzone_end=a.at("deadzone_end").template get<double>();
        configure(c,J0);
    }
    void reset(const Eigen::Vector3d& measured_rate) {
        if(!enabled_||!measured_rate.allFinite())throw std::invalid_argument("Invalid direct MRAC reset");
        state_=State{};state_.reference_rate=measured_rate;
        initialized_=true;has_input_=false;discrete_projection_active_=false;
    }
    Output evaluate(const State& s,const Input& in) const {
        Output out;const auto& c=config_;
        out.gradient=_attitude_commands_::weightedAttitudeErrorBody(in.Q,in.weights);
        out.rate_error=in.omega-s.reference_rate;out.reference_error=s.reference_rate-in.desired_rate;
        out.reference_command=c.reference_decay.cwiseProduct(in.desired_rate)+in.desired_rate_dot-c.reference_attitude_gain*out.gradient;
        out.reference_dot=-c.reference_decay.cwiseProduct(s.reference_rate)+out.reference_command;
        out.regressor=features(in,c.feature_scales);
        // Fixed -k_R*g is deliberately OUTSIDE the adaptive cancellation regressor.
        out.baseline=nominal_.kx.transpose()*in.omega+nominal_.kr.transpose()*out.reference_command-
            nominal_.theta.transpose()*out.regressor-c.attitude_torque_gain*out.gradient-in.nominal_aero_moment;
        out.adaptive=s.delta_kx.transpose()*in.omega+s.delta_kr.transpose()*out.reference_command-
            s.delta_theta.transpose()*out.regressor;
        out.torque=out.baseline+out.adaptive;
        if(c.deadzone_end>0.)out.gate=std::clamp((out.rate_error.norm()-c.deadzone_start)/(c.deadzone_end-c.deadzone_start),0.,1.);
        out.kx_dot=-c.adaptation_rates(0)*out.gate*(in.omega*out.rate_error.transpose()+c.leakage(0)*out.rate_error.norm()*s.delta_kx);
        out.kr_dot=-c.adaptation_rates(1)*out.gate*(out.reference_command*out.rate_error.transpose()+c.leakage(1)*out.rate_error.norm()*s.delta_kr);
        out.theta_dot=c.adaptation_rates(2)*out.gate*(out.regressor*out.rate_error.transpose()-c.leakage(2)*out.rate_error.norm()*s.delta_theta);
        bool active=false;
        out.kx_dot=projectGainDerivative(s.delta_kx,out.kx_dot,c.projection_inner(0),c.projection_outer(0),active);out.projection_active(0)=active;
        out.kr_dot=projectGainDerivative(s.delta_kr,out.kr_dot,c.projection_inner(1),c.projection_outer(1),active);out.projection_active(1)=active;
        out.theta_dot=projectGainDerivative(s.delta_theta,out.theta_dot,c.projection_inner(2),c.projection_outer(2),active);out.projection_active(2)=active;
        return out;
    }
    Output command(const Input& in) {
        if(!enabled_||!in.Q.allFinite()||!(in.Q.transpose()*in.Q).isApprox(Eigen::Matrix3d::Identity(),1.e-6)||in.Q.determinant()<=0.||
           !in.weights.allFinite()||(in.weights.array()<=0.).any()||!in.omega.allFinite()||!in.desired_rate.allFinite()||
           !in.desired_rate_dot.allFinite()||!in.nominal_aero_moment.allFinite()||!in.matched_features.allFinite())
            throw std::invalid_argument("Invalid direct MRAC input");
        if(!initialized_)reset(in.omega);
        const auto out=evaluate(state_,in);
        if(!out.torque.allFinite()||!out.reference_dot.allFinite()||!out.kx_dot.allFinite()||!out.kr_dot.allFinite()||!out.theta_dot.allFinite())
            throw std::runtime_error("Nonfinite direct MRAC output");
        last_input_=in;has_input_=true;return out;
    }
    void advance(double dt) {
        if(!enabled_)return;
        if(!has_input_||!std::isfinite(dt)||dt<=0.||dt>.1)throw std::invalid_argument("Direct MRAC requires fresh command and 0 < dt <= 0.1 s");
        const int count=static_cast<int>(std::ceil(dt/.002));const double h=dt/count;
        discrete_projection_active_=false;
        const auto offset=[](const State& s,const Output& o,double t){State v;
            v.reference_rate=s.reference_rate+t*o.reference_dot;v.delta_kx=s.delta_kx+t*o.kx_dot;
            v.delta_kr=s.delta_kr+t*o.kr_dot;v.delta_theta=s.delta_theta+t*o.theta_dot;return v;};
        const auto clamp=[&](auto& x,double radius){const double norm=x.norm();if(norm>radius){x*=radius/norm;discrete_projection_active_=true;}};
        for(int n=0;n<count;++n){
            const auto a=evaluate(state_,last_input_),b=evaluate(offset(state_,a,h/2.),last_input_),
                       c=evaluate(offset(state_,b,h/2.),last_input_),d=evaluate(offset(state_,c,h),last_input_);
            state_.reference_rate+=h/6.*(a.reference_dot+2.*b.reference_dot+2.*c.reference_dot+d.reference_dot);
            state_.delta_kx+=h/6.*(a.kx_dot+2.*b.kx_dot+2.*c.kx_dot+d.kx_dot);
            state_.delta_kr+=h/6.*(a.kr_dot+2.*b.kr_dot+2.*c.kr_dot+d.kr_dot);
            state_.delta_theta+=h/6.*(a.theta_dot+2.*b.theta_dot+2.*c.theta_dot+d.theta_dot);
            if(!state_.reference_rate.allFinite()||!state_.delta_kx.allFinite()||!state_.delta_kr.allFinite()||!state_.delta_theta.allFinite())
                throw std::runtime_error("Nonfinite direct MRAC state");
            clamp(state_.delta_kx,config_.projection_outer(0));clamp(state_.delta_kr,config_.projection_outer(1));clamp(state_.delta_theta,config_.projection_outer(2));
        }
        has_input_=false;
    }
private:
    Config config_;State state_;Input last_input_;Gains nominal_;ReferenceCertificate certificate_;
    bool enabled_=false,initialized_=false,has_input_=false,discrete_projection_active_=false;
};
} // namespace _direct_mrac_
