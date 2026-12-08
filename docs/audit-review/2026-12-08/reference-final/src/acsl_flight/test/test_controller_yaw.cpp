// SPDX-License-Identifier: BSD-3-Clause
// Included by the runner after the ACTUAL controller source, with test-only
// public access and a no-op logger. This is not a replacement controller model.
#include <random>
#include <iostream>
#include <stdexcept>
static unsigned checks=0;
static void require(bool v,const char* m) { ++checks; if(!v) throw std::runtime_error(m); }
static Eigen::Matrix3d rpy(double r,double p,double y) {
 return (Eigen::AngleAxisd(y,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(p,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(r,Eigen::Vector3d::UnitX())).toRotationMatrix();
}
int main() {
 try {
    flight_params params{};
    params.traj_params.waypoint_times_={0.,20.};
    params.traj_params.num_waypts=2;
    params.traj_params.piecewise_polynomial_coefficients_=std::vector<std::vector<double>>(3,std::vector<double>(8,0.));
    params.traj_params.piecewise_polynomial_coefficients_[2][7]=-1.;
    params.start_time=0.;params.landing_start_time=30.;params.landing_end_time=34.;params.end_time=35.;
    Controller c(&params,"test-no-logging");
    c.assign_from_rk4();
    std::mt19937 rng(508); std::uniform_real_distribution<double> d(-1.,1.);
#if GEOMETRIC
    std::ifstream direct_gain_file(CONTROLLER_GAIN_PATH);
    nlohmann::json direct_settings;direct_gain_file>>direct_settings;
    require(c.direct_mrac.enabled(),"temporary test-bound geometric gain file selects direct MRAC");
    require(c.direct_mrac.certificate().damping_lower_bound>0.,"actual configured diagonal reference passes uncertainty certificate");
    auto unset_settings=direct_settings;unset_settings["DIRECT_MRAC"]["inertia_uncertainty"]["entrywise_percent"]=nullptr;
    bool unset_rejected=false;try{c.direct_mrac.configureFromJson(unset_settings,test_inertia);}catch(const std::exception&){unset_rejected=true;}
    require(unset_rejected,"unset flight uncertainty rejected by actual configuration path");
    auto legacy_settings=direct_settings;legacy_settings["rotational_design"]="legacy";
    c.direct_mrac.configureFromJson(legacy_settings,test_inertia);
#if QRBP
    c.cim.aero_states={}; c.cim.aero_coeff={};
    c.cim.aero_dyn.inner_loop_dynamic_inv.setZero();
#endif
#if NA_EBCI
    c.cip.use_ebci=false;
#endif
    c.csm.K_hat_x_rot.setZero(); c.csm.K_hat_r_rot.setZero(); c.csm.Theta_hat_rot.setZero();
    // Actual desired-attitude/filter method: derivative of transported rate
    // must be its filter output, without adding a second cross product.
    c.cim.Rji=rpy(.2,-.3,.7); c.cim.omega<<.7,-.4,.5;
    c.cim.mu_tran_I<<2.,-1.,-20.; c.cim.mu_tran_I_dot<<.5,-.8,.2;
    c.cim.psi_user=.6;c.cim.psi_dot_user=.9;
    c.csm.state_omega_x_d_filter<<.1,-.2;
    c.csm.state_omega_y_d_filter<<.2,.3;
    c.csm.state_omega_z_d_filter<<-.2,.4;
    Eigen::Vector3d derivative;
    derivative<< (c.cip.C_filter_omega_d*c.csm.state_omega_x_d_filter)(0),
                  (c.cip.C_filter_omega_d*c.csm.state_omega_y_d_filter)(0),
                  (c.cip.C_filter_omega_d*c.csm.state_omega_z_d_filter)(0);
    c.compute_u1_R_d();
    require(c.cim.omega.cross(c.cim.omega_d).norm()>.01,"transport counterexample is nontrivial");
    require((c.cim.alpha_d-derivative).norm()<1.e-12,"filtered component derivative used exactly once");
    for(int n=0;n<200;++n) {
        c.cim.Rji=rpy(d(rng),d(rng),3.*d(rng));
        c.cim.R_d=rpy(d(rng),d(rng),3.*d(rng));
        c.cim.omega<<d(rng),d(rng),d(rng);
        c.csm.omega_ref<<d(rng),d(rng),d(rng);
        c.cim.omega_d<<d(rng),d(rng),d(rng);
        c.cim.alpha_d<<d(rng),d(rng),d(rng);
        c.csm.e_omega_ref_I<<d(rng),d(rng),d(rng);
#if QRBP
        c.cim.aero_dyn.inner_loop_dynamic_inv<<.01*d(rng),.01*d(rng),.01*d(rng);
#endif
        c.compute_rotational_control();
        // Q_dot=Q*hat(e_omega+z), including a nonzero reference-model lag z.
        const Eigen::Matrix3d Q=c.cim.R_d.transpose()*c.cim.Rji;
        const Eigen::Matrix3d G=c.cip.Ka_att.asDiagonal();
        const Eigen::Vector3d physical_rate_error=c.cim.omega-c.cim.omega_d;
        const double h=1.e-6;
        const Eigen::Matrix3d delta=Eigen::AngleAxisd(h*physical_rate_error.norm(),physical_rate_error.normalized()).toRotationMatrix();
        const auto potential=[&](const Eigen::Matrix3d& q){return (G*(Eigen::Matrix3d::Identity()-q)).trace();};
        const double potential_dot=(potential(Q*delta)-potential(Q*delta.transpose()))/(2.*h);
        require(std::abs(potential_dot-c.cim.Xi_e.dot(physical_rate_error))<1.e-8,"actual body gradient from moving-reference potential derivative");
        Eigen::Vector3d moment=c.cim.tau_rot_baseline;
#if QRBP
        moment+=c.cim.aero_dyn.inner_loop_dynamic_inv;
#endif
        const Eigen::Vector3d edot=test_inertia.ldlt().solve(moment-c.cim.omega.cross(test_inertia*c.cim.omega))-c.cim.omega_ref_dot;
        require((edot+c.cip.Kp_att*c.cim.Xi_e+c.cip.Kd_att*c.cim.omega_e).norm()<1.e-9,"nominal rate-error dynamics");
        const Eigen::Matrix3d Kp_inv=c.cip.Kp_att.inverse();
        const double Vdot=potential_dot+c.cim.omega_e.dot(Kp_inv*edot);
        const double identity=-c.cim.omega_e.dot(Kp_inv*c.cip.Kd_att*c.cim.omega_e)
                              +c.cim.Xi_e.dot(c.csm.omega_ref-c.cim.omega_d);
        require(std::abs(Vdot-identity)<1.e-8,"nominal energy identity retains reference-lag term");
        const Eigen::Vector3d ref_error_dot=c.cim.omega_ref_dot-c.cim.alpha_d;
        require((ref_error_dot+c.cip.Kp_omega_ref*c.cim.e_omega_ref+c.cip.Ki_omega_ref*c.csm.e_omega_ref_I).norm()<1.e-10,"reference-model component dynamics");
        require((c.cim.augmented_inner_loop_regressor.template head<3>()-c.cim.tau_rot_baseline).norm()<1.e-12,"adaptive regressor uses corrected baseline");
        require(c.cim.tau_rot.allFinite(),"actual rotational command finite");
    }
    c.cim.R_d.setIdentity();c.cim.omega.setZero();c.csm.omega_ref.setZero();
    c.cim.omega_d.setZero();c.csm.e_omega_ref_I.setZero();c.cim.alpha_d<<0.,0.,1.;
    c.cim.Rji.setIdentity();
#if QRBP
    c.cim.aero_dyn.inner_loop_dynamic_inv.setZero();
#endif
    c.compute_rotational_control();
    require(std::abs(c.cim.tau_rot_baseline.z()-test_inertia(2,2))<1.e-12,"positive yaw acceleration gives positive torque");
    c.cim.alpha_d.setZero();
    for(double deg:{0.,5.,90.,170.,179.,180.,181.,190.,270.,355.,360.}) {
        const double angle=deg*M_PI/180.;c.cim.Rji=rpy(0.,0.,angle);
        c.compute_rotational_control();
        const double expected=(c.cip.Ka_att.x()+c.cip.Ka_att.y())*std::sin(angle);
        require(std::abs(c.cim.Xi_e.z()-expected)<1.e-12,"actual smooth yaw restoring curve");
        if(deg==180.) require(c.cim.tau_rot_baseline.norm()<1.e-12,"YAW-06 retained: exact antipodal equilibrium");
    }
    // Preserve every single-axis gain, not only yaw; test both signs.
    for(int axis=0;axis<3;++axis) for(double angle:{-.8,-.01,.01,.8}) {
        c.cim.Rji=Eigen::AngleAxisd(angle,Eigen::Vector3d::Unit(axis)).toRotationMatrix();
        c.compute_rotational_control();
        const Eigen::Vector3d expected=(c.cip.Ka_att.sum()-c.cip.Ka_att(axis))*std::sin(angle)*Eigen::Vector3d::Unit(axis);
        require((c.cim.Xi_e-expected).norm()<1.e-12,"single-axis normalization preserved");
    }
    // Exactly matched, fixed reference: V_dot is nonpositive with the actual gains.
    c.cim.Rji=rpy(.4,-.3,1.2);c.cim.omega<<.2,-.7,.5;
    c.compute_rotational_control();
    Eigen::Vector3d torque=c.cim.tau_rot_baseline;
#if QRBP
    torque+=c.cim.aero_dyn.inner_loop_dynamic_inv;
#endif
    const Eigen::Vector3d acceleration=test_inertia.ldlt().solve(torque-c.cim.omega.cross(test_inertia*c.cim.omega));
    const double Vdot=c.cim.Xi_e.dot(c.cim.omega)+c.cim.omega.dot(c.cip.Kp_att.inverse()*acceleration);
    require(Vdot<0.,"matched nominal energy strictly decreases at nonzero rate");
    c.cim.omega.setZero();
    // Every weighted principal-axis half turn is an undesired critical point.
    for(int axis=0;axis<3;++axis) {
        c.cim.Rji=Eigen::AngleAxisd(M_PI,Eigen::Vector3d::Unit(axis)).toRotationMatrix();
        c.compute_rotational_control();
        require(c.cim.Xi_e.norm()<1.e-12,"weighted half-turn equilibrium");
    }
    // Nonzero estimates exercise leakage, which zero-initialized tests cannot see.
    // Stay strictly inside each projection's inner ball to isolate adaptation.
    for(int n=0;n<100;++n) {
        c.cim.Rji=rpy(.2*d(rng),.2*d(rng),d(rng));
        c.cim.omega<<1.+d(rng),-1.+d(rng),.8+d(rng);
        c.csm.omega_ref.setZero();c.cim.omega_d.setZero();
        c.cim.alpha_d<<.2,-.3,.4;c.csm.e_omega_ref_I.setZero();
        for(int i=0;i<c.csm.K_hat_x_rot.size();++i)c.csm.K_hat_x_rot.data()[i]=.002*d(rng);
        for(int i=0;i<c.csm.K_hat_r_rot.size();++i)c.csm.K_hat_r_rot.data()[i]=.002*d(rng);
        for(int i=0;i<c.csm.Theta_hat_rot.size();++i)c.csm.Theta_hat_rot.data()[i]=.002*d(rng);
        c.compute_rotational_control();
        const Eigen::RowVector3d q=c.cim.omega_e.transpose()*c.cip.P_rot*c.cip.B_rot;
        const double gate=c.cim.dead_zone_value_rotational;
        require(gate>0.,"nonzero adaptation gate in leakage regression");
        require(!c.cim.proj_op_activated_K_hat_x_rotational &&
                !c.cim.proj_op_activated_K_hat_r_rotational &&
                !c.cim.proj_op_activated_Theta_hat_rotational,"interior test excludes projection effects");
        const auto residual_x=(c.cim.K_hat_x_rot_dot+gate*c.cip.Gamma_x_rot*c.cim.omega*q).eval();
        const auto residual_r=(c.cim.K_hat_r_rot_dot+gate*c.cip.Gamma_r_rot*c.cim.omega_cmd*q).eval();
        const auto residual_theta=(c.cim.Theta_hat_rot_dot-gate*c.cip.Gamma_Theta_rot*c.cim.augmented_inner_loop_regressor*q).eval();
        require((residual_x+gate*c.cip.sigma_x_rotational*q.norm()*c.cip.Gamma_x_rot*c.csm.K_hat_x_rot).norm()<1.e-10,"actual Kx leakage negative");
        require((residual_r+gate*c.cip.sigma_r_rotational*q.norm()*c.cip.Gamma_r_rot*c.csm.K_hat_r_rot).norm()<1.e-10,"actual Kr leakage negative");
        require((residual_theta+gate*c.cip.sigma_Theta_rotational*q.norm()*c.cip.Gamma_Theta_rot*c.csm.Theta_hat_rot).norm()<1.e-10,"actual Theta leakage negative");
        require((c.csm.Theta_hat_rot.array()*residual_theta.array()).sum()<0.,"Theta leakage shrinks estimate norm");
        const double lo=c.cip.dead_zone_delta_rotational*c.cip.dead_zone_e0_rotational;
        const double hi=c.cip.dead_zone_e0_rotational;
        const double expected_gate=std::clamp((c.cim.omega_e.norm()-lo)/(hi-lo),0.,1.);
        require(std::abs(gate-expected_gate)<1.e-14,"actual dead-zone thresholds");
    }
    // Section 6's rate-only ideal matching absorbs/cancels the baseline.
    // The identity baseline block is deliberately OUTSIDE configured bounds:
    // this is an algebraic counterexample, not a simulated reachable state.
    c.csm.K_hat_x_rot.setZero();c.csm.K_hat_r_rot.setZero();c.csm.Theta_hat_rot.setZero();
    c.cim.omega.setZero();c.csm.omega_ref.setZero();c.cim.omega_d.setZero();
    c.cim.alpha_d.setZero();c.csm.e_omega_ref_I.setZero();c.cim.Rji=rpy(.2,-.3,.7);
    c.compute_rotational_control();
    require(c.cim.omega_e.isZero() && c.cim.Xi_e.norm()>.1,"zero rate error is not zero attitude error");
    require(c.cim.tau_rot.norm()>.01,"nominal attitude feedback moves away from zero rate error");
    const double outer_radius=std::sqrt(c.cip.projection_x_max_Theta_rotational+c.cip.projection_epsilon_Theta_rotational);
    require(outer_radius<std::sqrt(3.),"identity baseline matching block excluded by configured bound");
    c.csm.Theta_hat_rot.template topRows<3>().setIdentity();
    c.compute_rotational_control();
    require(c.cim.tau_rot.norm()<1.e-12,"ideal baseline cancellation removes attitude restoring torque");
    c.csm.Theta_hat_rot.setZero();
    // Existing stacked-ball projection can increase the parameter Lyapunov
    // term weighted by an unknown positive diagonal input effectiveness.
    Eigen::Matrix3d X=Eigen::Matrix3d::Zero(),ideal=Eigen::Matrix3d::Zero();
    X(0,0)=.1;X(1,1)=1.1;ideal(0,0)=.9;
    const Eigen::Matrix3d Lambda=Eigen::Vector3d(100.,.01,1.).asDiagonal();
    const auto proj=_projection_operator_::_ball_::projectionMatrix(X,X,1.,1.);
    require(ideal.squaredNorm()<1. && X.squaredNorm()>1.,"projection diagnostic uses admissible ideal");
    const double weighted=((X-ideal).transpose()*(proj.projected_matrix-X)*Lambda).trace();
    require(weighted>1.,"documented projection metric gap reproduced");
    // Actual direct-MRAC path: independent controller-gain matrices.
    c.direct_mrac.configureFromJson(direct_settings,test_inertia);
#if NA_EBCI
    c.cip.use_ebci=true;
#endif
    c.cim.Rji=rpy(.2,-.3,1.2);c.cim.R_d.setIdentity();
    c.cim.omega<<.3,-.4,.5;c.cim.omega_d.setZero();c.cim.alpha_d.setZero();
#if QRBP
    c.cim.aero_dyn.inner_loop_dynamic_inv<<.01,-.02,.03;
    c.cim.aero_states.v_norm_sq=25.;c.cim.aero_states.alpha=.2;c.cim.aero_states.beta=-.15;
    c.cim.aero_coeff.Cm_up=.01;c.cim.aero_coeff.Cm_lw=-.002;
    c.cim.aero_coeff.Cl_up=.3;c.cim.aero_coeff.Cl_lw=.4;c.cim.aero_coeff.Cd_up=.02;c.cim.aero_coeff.Cd_lw=.03;
#endif
    c.compute_rotational_control();
    require(c.cim.direct_mrac_active,"actual source selects direct gain MRAC");
    require(c.cim.omega_e.isZero(),"actual source warm-starts direct reference at measured rate");
    for(int n=0;n<100;++n){
        c.cim.Rji=rpy(.4*d(rng),.4*d(rng),2.*d(rng));c.cim.omega<<d(rng),d(rng),d(rng);
        c.cim.omega_d<<.2*d(rng),.2*d(rng),.2*d(rng);c.cim.alpha_d<<.3*d(rng),.3*d(rng),.3*d(rng);
        c.csm.K_hat_x_rot.setConstant(.5);c.csm.K_hat_r_rot.setConstant(.6);c.csm.Theta_hat_rot.setConstant(.7);c.csm.e_omega_ref_I.setConstant(20.);
        c.compute_rotational_control();const auto& cfg=c.direct_mrac.config();
        const Eigen::Vector3d r=cfg.reference_decay.cwiseProduct(c.cim.omega_d)+c.cim.alpha_d-cfg.reference_attitude_gain*c.cim.Xi_e;
        require((c.cim.omega_cmd-r).norm()<1.e-12,"actual direct reference command");
        require((c.cim.omega_ref_dot+cfg.reference_decay.cwiseProduct(c.csm.omega_ref)-r).norm()<1.e-12,"actual diagonal reference decay");
        _direct_mrac_::Vector10 phi;const double p=c.cim.omega.x(),q=c.cim.omega.y(),w=c.cim.omega.z();
        phi<<p*p,q*q,w*w,q*w,p*w,p*q,0.,0.,0.,1.;
#if QRBP
        phi(6)=25.*(.01-.002);phi(7)=25.*std::sin(-.15)*(.02+.03);
        phi(8)=25.*(std::cos(.2)*(.3+.4)+std::cos(-.15)*std::sin(.2)*(.02+.03));
#endif
        phi=phi.cwiseQuotient(cfg.feature_scales);
        Eigen::Vector3d expected=c.cim.direct_kx.transpose()*c.cim.omega+c.cim.direct_kr.transpose()*r-
            c.cim.direct_theta.transpose()*phi-cfg.attitude_torque_gain*c.cim.Xi_e;
#if QRBP
        expected-=c.cim.aero_dyn.inner_loop_dynamic_inv;
#endif
        require((c.cim.tau_rot-expected).norm()<1.e-12,"actual direct controller gains and full regressor reach torque");
        require((c.cim.u.template segment<3>(1)-expected).norm()<1.e-12,"direct torque reaches allocation input");
        require(c.csm.e_omega_ref_I.isZero(),"old reference integral excluded");
        require(c.cim.K_hat_x_rot_dot.isZero()&&c.cim.K_hat_r_rot_dot.isZero()&&c.cim.Theta_hat_rot_dot.isZero(),"old rotational derivatives frozen");
#if NA_EBCI
        require(c.cim.tau_ebci_rot.isZero(),"unproved legacy EBCI torque excluded from direct design");
#endif
        c.direct_mrac.advance(.002);const auto& state=c.direct_mrac.state();
        require(state.delta_kx.norm()<=cfg.projection_outer(0)+1.e-12&&state.delta_kr.norm()<=cfg.projection_outer(1)+1.e-12&&state.delta_theta.norm()<=cfg.projection_outer(2)+1.e-12,"direct gain bounds after advancement");
    }
    require((c.cim.direct_kx+c.direct_mrac.config().reference_decay.asDiagonal()*c.cim.direct_kr).norm()>1.e-6,"actual adapted gains are independent of a single inertia parameter");
    // FS-006: exercise the production stage RHS, not injected derivative caches.
    const Eigen::Quaterniond sample(rpy(.1,-.1,.3));
    c.update(0.,1.,0.,0.,.1,.2,.3,sample.w(),sample.x(),sample.y(),sample.z(),.1,-.1,.3,.1,.2,.3);
    c.compute_translational_control_in_I();
    c.compute_translational_control_rate();
    c.compute_u1_R_d();
    c.compute_rotational_control();
    c.model(c.y,c.dy,0.);
    int start=12+c.csm.e_tran_pos_I.size()+c.csm.e_tran_pos_ref_I.size()+c.csm.x_tran_ref.size()+c.csm.K_hat_x_tran.size()+c.csm.K_hat_r_tran.size()+c.csm.Theta_hat_tran.size();
#if QRBP
    start+=c.csm.Theta1_hat_tran.size();
#endif
    const int end=start+6+c.csm.K_hat_x_rot.size()+c.csm.K_hat_r_rot.size()+c.csm.Theta_hat_rot.size();
    for(int i=start;i<end;++i)require(c.dy[i]==0.,"legacy rotational RK slots frozen");
    require(std::abs(c.dy[12]-1.)<1.e-12,"translational state derivative recomputed from measurement and stage reference");
#if TWO_LAYER
    double auxiliary_norm=0.;
    for(int i=end;i<NSI;++i) auxiliary_norm+=c.dy[i]*c.dy[i];
    require(std::isfinite(auxiliary_norm)&&auxiliary_norm>0.,"2L translational derivatives recomputed and active");
#endif
    Controller running(&params,"test-direct-run");
    const Eigen::Quaterniond launch(rpy(.2,-.3,.7));
    running.update(0.,0.,0.,0.,0.,0.,0.,launch.w(),launch.x(),launch.y(),launch.z(),.2,-.3,.7,0.,0.,0.);
    running.run(.002);const Eigen::Vector3d first=running.direct_mrac.state().reference_rate;
    require(first.norm()>1.e-6&&running.cim.tau_rot.allFinite(),"actual run advances direct reference and produces finite torque");
    running.update(.002,0.,0.,0.,0.,0.,0.,launch.w(),launch.x(),launch.y(),launch.z(),.2,-.3,.7,0.,0.,0.);
    running.run(.002);
    require((running.csm.omega_ref-first).norm()<1.e-12,"direct state survives old RK unpacking");
    require((running.direct_mrac.state().reference_rate-first).norm()>1.e-6,"direct state advances once per run");

    // Nonzero outer-loop estimates exercise the remaining leakage migration in
    // actual geometric source; projection must be inactive for this isolation.
    running.cim.x_tran_pos<<1.,-.5,.7;running.cim.x_tran_vel<<.2,-.1,.3;
    running.cim.x_tran<<running.cim.x_tran_pos,running.cim.x_tran_vel;
    running.csm.x_tran_ref.setZero();
    running.csm.K_hat_x_tran.setConstant(.001);running.csm.K_hat_r_tran.setConstant(.001);
    running.csm.Theta_hat_tran.setConstant(.001);
#if TWO_LAYER
    running.csm.e_aux_tran.setZero();running.csm.K_hat_g_tran.setConstant(.001);
#endif
    running.compute_translational_control_in_I();
#if TWO_LAYER
    const Eigen::RowVector3d outer_q=running.cim.eps_tran.transpose()*running.cip.P_tran*running.cip.B_tran;
#else
    const Eigen::RowVector3d outer_q=running.cim.e_tran.transpose()*running.cip.P_tran*running.cip.B_tran;
#endif
    const double outer_gate=running.cim.dead_zone_value_translational;
    require(outer_gate>0. && !running.cim.proj_op_activated_Theta_hat_translational,"outer leakage test uses active gate and interior estimate");
    const auto theta_leak=(running.cim.Theta_hat_tran_dot-outer_gate*running.cip.Gamma_Theta_tran*running.cim.augmented_outer_loop_regressor*outer_q).eval();
    require((theta_leak+outer_gate*running.cip.sigma_Theta_translational*outer_q.norm()*running.cip.Gamma_Theta_tran*running.csm.Theta_hat_tran).norm()<1.e-10,"actual outer Theta leakage is damping");
#if TWO_LAYER
    const auto g_leak=(running.cim.K_hat_g_tran_dot+outer_gate*running.cip.Gamma_g_tran*running.cim.e_tran*outer_q).eval();
    require(!running.cim.proj_op_activated_K_hat_g_translational,"2L gain leakage test is interior");
    require((g_leak+outer_gate*running.cip.sigma_g_translational*outer_q.norm()*running.cip.Gamma_g_tran*running.csm.K_hat_g_tran).norm()<1.e-10,"2L negative-regressor gradient retained with damping leakage");
#endif

#else
    require(c.cim.eta_rot_d.isZero(),"defined first-call zero-force fallback");
    // Exercise actual update(), not an independently reimplemented assignment.
    Eigen::Quaterniond q(rpy(.2,-.3,.7));
    c.update(0.,0.,0.,0.,0.,0.,0.,q.w(),q.x(),q.y(),q.z(),.2,-.3,.7,.1,.2,.3);
    require((c.cim.q.coeffs()-q.coeffs()).norm()<1.e-12,"actual update preserves all quaternion components");
    for(int n=0;n<200;++n) {
        const double roll=.8*d(rng),pitch=.8*d(rng),yaw=3.2*d(rng),thrust=1.+50.*std::abs(d(rng));
        c.cim.mu_tran_I=-thrust*rpy(roll,pitch,yaw).col(2);
        c.cim.eta_rot_d(2)=yaw;c.ud.setUserDefinedYaw(yaw);
        c.cim.R_I_J=rpy(d(rng),d(rng),d(rng)).transpose();
        c.compute_u1_eta_d();
        require(std::abs(c.cim.eta_rot_d.x()-roll)<1.e-12,"actual desired roll");
        require(std::abs(c.cim.eta_rot_d.y()-pitch)<1.e-12,"actual desired pitch");
        require(std::abs(c.cim.u(0)-thrust)<1.e-10,"actual desired thrust");
        require((-c.cim.u(0)*rpy(c.cim.eta_rot_d.x(),c.cim.eta_rot_d.y(),yaw).col(2)-c.cim.mu_tran_I).norm()<1.e-10,"actual command reconstructs force");
        require((c.cim.mu_tran_J-c.cim.R_I_J*c.cim.mu_tran_I).norm()<1.e-12,"body-force diagnostic keeps original frame");
    }
    c.cim.mu_tran_I.setZero();c.cim.eta_rot_d<<.2,-.3,0.;c.ud.setUserDefinedYaw(0.);
    c.compute_u1_eta_d();
    require(c.cim.u(0)==0.&&c.cim.eta_rot_d.x()==.2&&c.cim.eta_rot_d.y()==-.3,"actual zero-force fallback");
#endif
    std::cout<<"PASS actual controller: "<<CONTROLLER_LABEL<<"; "<<checks<<" checks\n";
 }catch(const std::exception& e){std::cerr<<"FAIL "<<CONTROLLER_LABEL<<": "<<e.what()<<"\n";return 1;}
}
