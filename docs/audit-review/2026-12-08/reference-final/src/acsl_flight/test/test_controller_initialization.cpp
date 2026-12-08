// SPDX-License-Identifier: BSD-3-Clause
// Included after each actual controller by run_integration_tests.py --suite initialization.
#include <cstring>
#include <iostream>
#include <limits>
#include <new>
#include <stdexcept>
static unsigned checks=0;
static void require(bool ok,const char* why) { ++checks; if(!ok) throw std::runtime_error(why); }
static double distance(const State& a,const State& b) {
    double e=0.; for(std::size_t i=0;i<a.size();++i) e=std::max(e,std::abs(a[i]-b[i])); return e;
}
static bool finite(const State& a) { for(double v:a) if(!std::isfinite(v)) return false; return true; }
static const Eigen::Vector3d position(.3,-.2,-1.), velocity(.03,-.02,.01), rate(.07,-.04,.09);
static void update(Controller& c,double t,double shift=0.) {
    const Eigen::Quaterniond q(Eigen::AngleAxisd(1.3,Eigen::Vector3d::UnitZ())*
        Eigen::AngleAxisd(-.12,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(.08,Eigen::Vector3d::UnitX()));
    c.update(t,position.x()+shift,position.y(),position.z(),velocity.x(),velocity.y(),velocity.z(),
        q.w(),q.x(),q.y(),q.z(),.08,-.12,1.3,rate.x(),rate.y(),rate.z());
}
// FF bytes expose uninitialized doubles as NaNs. No memset is applied to a live object.
struct PoisonedController {
    alignas(Controller) unsigned char storage[sizeof(Controller)];
    Controller* p;
    explicit PoisonedController(flight_params& params) {
        std::memset(storage,0xff,sizeof storage);
        p=new(storage) Controller(&params,"initialization-no-logging");
    }
    ~PoisonedController() { p->~Controller(); }
};
static void check_start(Controller& c) {
    require(finite(c.y)&&c.cim.u.allFinite(),"finite startup state/output from poisoned storage");
#if HAS_XREF
    require((c.csm.x_tran_ref.head<3>()-position).norm()<1.e-12,"reference position uses latest sample");
    require((c.csm.x_tran_ref.tail<3>()-velocity).norm()<1.e-12,"reference velocity uses latest sample");
#endif
#if HAS_RATE_REF
    require((c.RATE_REF-rate).norm()<1.e-12,"reference angular rate uses measured rate");
#endif
    require(c.csm.e_tran_pos_I.norm()==0.,"position integrator starts at zero before integration");
#if GEOMETRIC_FILTER
    require(c.cim.internal_state_mu_x_filter.norm()+c.cim.internal_state_mu_y_filter.norm()+
            c.cim.internal_state_mu_z_filter.norm()<1.e-9,"force filter starts at actual-command equilibrium");
    require(c.cim.mu_tran_I_dot.norm()<1.e-9,"no artificial force derivative at startup");
    require(std::abs(c.cim.mu_tran_I.x())+std::abs(c.cim.mu_tran_I.y())>.001,
            "non-hover initial force exercises more than a hover seed");
    require((c.cim.R_d-c.cim.Rji).norm()>.1,"initial attitude mismatch is retained");
#if HYBRID
    require((c.cim.mu_tran_I_filtered-c.cim.mu_tran_I).norm()<1.e-9,"hybrid lowpass starts at actual first optimizer command");
    require(c.cim.number_of_hybrid_resets==0,"startup mismatch does not create hybrid reset");
#else
    require(c.cim.internal_state_omega_x_d_filter.norm()+c.cim.internal_state_omega_y_d_filter.norm()+
            c.cim.internal_state_omega_z_d_filter.norm()<1.e-9,"angular command filters start at equilibrium");
#endif
#elif !PLAIN_NMPC
    require(c.cim.internal_state_roll_d_filter.norm()+c.cim.internal_state_pitch_d_filter.norm()<1.e-9,
            "Euler angle differentiators start at commanded attitude equilibrium");
    require(c.cim.eta_rot_rate_d.head<2>().norm()<1.e-9,"no artificial roll/pitch command rate");
    require(std::abs(c.cim.eta_rot_d(2)-c.ud.getUserDefinedYaw())<1.e-12,"desired yaw is preserved");
    require(std::abs(c.cim.eta_rot_rate_d(2)-c.ud.getUserDefinedYawRate())<1.e-12,"desired yaw rate is preserved");
    require(std::abs(c.cim.eta_rot_d(2)-c.cim.eta_rot(2))>.1,"actual yaw error is retained");
#if QUADM_PID
    require(c.cim.internal_state_roll_dot_d_filter.norm()+c.cim.internal_state_pitch_dot_d_filter.norm()<1.e-9,
            "Euler acceleration cascade starts at equilibrium");
    require(std::abs(c.cim.eta_rot_acceleration_d(2)-c.ud.getUserDefinedYawRateDot())<1.e-12,
            "explicit yaw acceleration preserved");
#else
    require(c.cim.internal_state_omega_x_d_filter.norm()+c.cim.internal_state_omega_y_d_filter.norm()+
            c.cim.internal_state_omega_z_d_filter.norm()<1.e-9,"body-rate acceleration cascade starts at equilibrium");
#endif
#endif
#if LOCKSTEP_TEST && !PLAIN_NMPC
    require(std::abs(c.ud.getUserDefinedYawRate()-.4)<1.e-12,"nonzero commanded yaw rate exercised");
#endif
}
int main() { try {
    flight_params params{};
    params.arm_time=5.; params.start_time=10.;
    params.landing_start_time=30.; params.landing_end_time=34.; params.end_time=35.;
    params.traj_params.waypoint_times_={0.,20.}; params.traj_params.num_waypts=2;
    params.traj_params.piecewise_polynomial_coefficients_=std::vector<std::vector<double>>(3,std::vector<double>(8,0.));
    params.traj_params.piecewise_polynomial_coefficients_[2][7]=-1.;
#if LOCKSTEP_TEST
    auto& ref=_piecewise_polynomial_trajectory_::lockstep_reference_store;
    ref={}; ref.position=Eigen::Vector3d(0.,0.,-1.);
    ref.angle.z()=.6; ref.angular_rate.z()=.4; ref.angular_rate_dot.z()=.2;
#endif
    PoisonedController instance(params); auto& c=*instance.p;
    check_constructor_storage(c);
    require(finite(packed(c)),"integrated member storage defined before update");
    require(c.get_t1()==0.F&&c.get_t8()==0.F,"no constructor actuator output");
    bool rejected=false; try { c.run(.001); } catch(const std::logic_error&) { rejected=true; }
    require(rejected,"run before any update rejected");
    // Acquisition updates before activation neither integrate nor emit control.
    // The final settled sample, rather than an earlier acquisition sample, seeds the models.
    update(c,1.,.05); update(c,5.,.02); update(c,9.99,.01); update(c,10.);
    State zero{};
    require(distance(c.y,zero)==0.&&c.get_t1()==0.F,"updates alone do not advance controller or publish commands");
    c.run(.0001); check_start(c);
    const State first=c.y; const auto first_u=c.cim.u;
    // Pack/unpack is lossless, including two-layer and legacy blocks.
    const auto saved_csm=c.csm; const State saved_y=c.y;
    c.assign_from_rk4(); c.pack_integrated_state();
    require(distance(c.y,saved_y)==0.,"startup packing matches integration layout exactly");
    c.csm=saved_csm;
    for(int i=1;i<=8;++i) {
        const State before=c.y;
        update(c,10.+i*.0001,.02);
        require(distance(packed(c),before)==0.,"update preserves all evolved integrated states");
#if HAS_XREF
        const auto xref=c.csm.x_tran_ref;
#endif
        c.run(.0001);
#if HAS_XREF
        require((c.csm.x_tran_ref-xref).norm()<1.e-12,"later runs do not reseed measured reference states");
#endif
        require(finite(c.y)&&c.cim.u.allFinite(),"finite repeated control execution");
    }
    PoisonedController fresh(params); update(*fresh.p,10.); fresh.p->run(.0001);
    require(distance(fresh.p->y,first)<1.e-10&&(fresh.p->cim.u-first_u).norm()<1.e-9,
            "new mission instance reproduces clean startup with no retained gains/integrals");
    rejected=false; try { update(c,0.); } catch(const std::invalid_argument&) { rejected=true; }
    require(rejected,"time reversal cannot silently restart controller");
    rejected=false; try { c.run(.001); } catch(const std::logic_error&) { rejected=true; }
    require(rejected,"failed instance cannot resume");
    PoisonedController invalid(params);
    rejected=false;
    try { invalid.p->update(10.,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0); }
    catch(const std::invalid_argument&) { rejected=true; }
    require(rejected,"zero quaternion rejected before measured-state mutation");
    rejected=false;
    try { _controller_initialization_::filterEquilibrium(Eigen::Matrix2d::Zero(),Eigen::Vector2d::Ones(),1.); }
    catch(const std::invalid_argument&) { rejected=true; }
    require(rejected,"singular initial filter equilibrium rejected");
#if GEOMETRIC_FILTER
    PoisonedController bad_filter(params); update(*bad_filter.p,10.);
    bad_filter.p->cip.A_filter_mu.setZero();
    rejected=false; try { bad_filter.p->run(.001); } catch(const std::invalid_argument&) { rejected=true; }
    require(rejected,"actual controller rejects singular startup filter");
    rejected=false; try { update(*bad_filter.p,10.01); } catch(const std::logic_error&) { rejected=true; }
    require(rejected,"partial initialization cannot be retried");
#endif
    std::cout<<"PASS initialization "<<CONTROLLER_LABEL<<": "<<checks<<" checks\n";
} catch(const std::exception& e) {
    std::cerr<<"FAIL initialization "<<CONTROLLER_LABEL<<": "<<e.what()<<"\n"; return 1;
}}
