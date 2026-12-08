// FS-002: compiled with the complete production MRAC_PID.cpp by the runner.
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
using State = decltype(std::declval<Controller>().y);
using Vec2 = Eigen::Vector2d;
using Mat2 = Eigen::Matrix2d;
using namespace _qrbp_;

struct Filter {
    const char* name;
    Vec2* state;
    Vec2* derivative;
};
std::vector<Filter> filters(Controller& c) {
    return {
        {"q roll", &c.csm.state_roll_d_filter_q, &c.cim.internal_state_roll_d_filter_q},
        {"q pitch", &c.csm.state_pitch_d_filter_q, &c.cim.internal_state_pitch_d_filter_q},
        {"q roll rate", &c.csm.state_roll_dot_d_filter_q, &c.cim.internal_state_roll_dot_d_filter_q},
        {"q pitch rate", &c.csm.state_pitch_dot_d_filter_q, &c.cim.internal_state_pitch_dot_d_filter_q},
        {"b pitch", &c.csm.state_pitch_d_filter_b, &c.cim.internal_state_pitch_d_filter_b},
        {"b yaw", &c.csm.state_yaw_d_filter_b, &c.cim.internal_state_yaw_d_filter_b},
        {"b pitch rate", &c.csm.state_pitch_dot_d_filter_b, &c.cim.internal_state_pitch_dot_d_filter_b},
        {"b yaw rate", &c.csm.state_yaw_dot_d_filter_b, &c.cim.internal_state_yaw_dot_d_filter_b}
    };
}
void seed_other_derivatives(Controller& c) {
    auto& m=c.cim;
    m.e_tran_pos.setZero(); m.e_eta.setZero(); m.x_tran_ref_dot.setZero();
    m.e_tran_pos_ref.setZero(); m.K_hat_x_tran_dot.setZero();
    m.K_hat_r_tran_dot.setZero(); m.Theta_hat_tran_dot.setZero();
    m.e_omega_ref.setZero(); m.omega_ref_dot_rot.setZero();
    m.K_hat_x_rot_dot.setZero(); m.K_hat_r_rot_dot.setZero(); m.Theta_hat_rot_dot.setZero();
}
int main() {
    flight_params params{};
    params.arm_time=5.; params.start_time=10.;
    params.traj_params.waypoint_times_={0.,20.};
    params.traj_params.num_waypts=2;
    params.traj_params.piecewise_polynomial_coefficients_=
        std::vector<std::vector<double>>(3,std::vector<double>(8,0.));
    Controller c(&params,"fs002-no-logging");
    auto fs=filters(c);
    int checks=0, failures=0;
    auto check=[&](bool ok,const std::string& name){
        ++checks; if(!ok){++failures; std::cerr<<"FAIL: "<<name<<'\n';}
    };
    auto close=[](double a,double b){return std::isfinite(a)&&std::abs(a-b)<1.e-11;};
    // Poison explicitly before init(): reproducible initialization regression,
    // with no attempt to read indeterminate Eigen storage on the baseline.
    for(auto& f:fs) f.derivative->setConstant(123.);
    c.cim.internal_state_yaw_dot_d_filter_q.setConstant(456.);
    c.cim.eta_rot_rate_d_q.setConstant(12.);
    c.cim.eta_rot_rate_d_b.setConstant(-13.);
    c.init();
    for(auto& f:fs) check(f.derivative->isZero(0.),std::string("init ")+f.name);
    check(c.cim.internal_state_yaw_dot_d_filter_q.isZero(0.),"init unused q yaw derivative");
    check(c.cim.eta_rot_rate_d_q.isZero(0.),"init retained q rate");
    check(c.cim.eta_rot_rate_d_b.isZero(0.),"init retained b rate");

    // Distinct sentinels detect any swap among all eight q/b filter blocks.
    seed_other_derivatives(c);
    for(std::size_t j=0;j<fs.size();++j) *fs[j].derivative=Vec2(10.+2*j,11.+2*j);
    c.cim.internal_state_yaw_dot_d_filter_q=Vec2(-901.,-902.);
    State rhs; rhs.fill(0.); c.model(c.y,rhs,0.);
    for(std::size_t j=0;j<fs.size();++j)
        for(int k=0;k<2;++k) check(rhs[2*j+k]==(*fs[j].derivative)(k),std::string("pack ")+fs[j].name);
    for(std::size_t i=0;i<16;++i)c.y[i]=100.+i;
    c.assign_from_rk4();
    for(std::size_t j=0;j<fs.size();++j)
        for(int k=0;k<2;++k)check((*fs[j].state)(k)==100.+2*j+k,std::string("unpack ")+fs[j].name);

    // Actual command/filter routine in both modes, both signs, and zero/nonzero
    // states. Frames are supplied explicitly to isolate this from FS-001.
    // Nonfilter RHS is finite and seeded; full nonlinear run() is not claimed.
    Mat2 A; A<<-50.,-2500.,1.,0.;
    for(bool biplane:{false,true})for(double sign:{-1.,1.})for(bool nonzero:{false,true}) {
        c.y.fill(0.); c.assign_from_rk4(); seed_other_derivatives(c);
        is_biplane=biplane;
        c.cim.R_I_Jq.setIdentity(); c.cim.R_I_Jb.setIdentity();
        c.cim.mu_tran_I=Eigen::Vector3d(0.,sign*2.,-10.);
        c.ud.updateUserDefinedTrajectory(0.);
        c.cim.eta_rot_rate_d_q.setZero(); c.cim.eta_rot_rate_d_b.setZero();
        // Explicit retained rate: existing FS-007 behavior, not current output.
        c.cim.eta_rot_rate_d_b(2)=sign*0.6;
        const Vec2 x=nonzero ? Vec2(sign*0.01,-sign*0.002) : Vec2::Zero().eval();
        c.csm.state_yaw_dot_d_filter_b=x;
        c.y[14]=x(0); c.y[15]=x(1);
        c.cim.internal_state_yaw_dot_d_filter_q=Vec2(-901.,-902.);
        c.compute_u1_eta_d();
        const Vec2 expected=A*x+Vec2(sign*0.6,0.);
        check(close(c.cim.eta_rot_d_b(2),sign*std::atan2(2.,10.)),"nonzero b yaw command");
        for(int k=0;k<2;++k) check(close(c.cim.internal_state_yaw_dot_d_filter_b(k),expected(k)),"computed yaw derivative");
        rhs.fill(0.); c.model(c.y,rhs,0.);
        for(int k=0;k<2;++k) check(close(rhs[14+k],expected(k)),"computed derivative reaches packed slot");
        const double h=0.001;
        int calls=0;
        auto system=[&](const State& y,State& dy,double t){
            ++calls;
            // Neutralize FS-003's unrelated unassigned tail on raw dev only.
            // All active derivatives remain produced by the real model().
            dy.fill(0.); c.model(y,dy,t);
        };
        c.rk4.do_step(system,c.y,0.,h); c.assign_from_rk4();
        check(calls==4,"four actual RK4 calls");
        const Vec2 next=x+h*expected; // Exact for the existing held RHS (FS-006).
        for(int k=0;k<2;++k)check(close(c.csm.state_yaw_dot_d_filter_b(k),next(k)),"cached-RHS yaw update");
        c.compute_u1_eta_d();
        check(close(c.cim.eta_rot_acceleration_d_b(2),375.*next(0)),"updated yaw acceleration output");
        check(close(c.cim.eta_rot_acceleration_d(2),biplane?375.*next(0):c.ud.getUserDefinedYawRateDot()),"mode-selected yaw acceleration");
        // q/b switches preserve all active filter states under existing reset.
        const State before=c.y;
        c.reset_integrator_states();
        for(std::size_t i=0;i<16;++i)check(c.y[i]==before[i],"filter preserved by mode reset");
    }
    // End-to-end command-to-filter propagation from defined zero conditions.
    c.y.fill(0.); c.assign_from_rk4(); seed_other_derivatives(c);
    is_biplane=true; c.cim.R_I_Jq.setIdentity(); c.cim.R_I_Jb.setIdentity();
    c.cim.mu_tran_I=Eigen::Vector3d(0.,2.,-10.);
    c.cim.eta_rot_rate_d_q.setZero(); c.cim.eta_rot_rate_d_b.setZero();
    c.cim.internal_state_yaw_dot_d_filter_q=Vec2(-901.,-902.);
    const double h=.001, yaw=std::atan2(2.,10.);
    // Existing order: tick 1 advances first filter; tick 2 publishes its rate;
    // tick 3 uses that retained rate to advance the acceleration filter.
    for(int tick=0;tick<3;++tick){
        c.compute_u1_eta_d();
        auto system=[&](const State& y,State& dy,double t){dy.fill(0.);c.model(y,dy,t);};
        c.rk4.do_step(system,c.y,tick*h,h); c.assign_from_rk4();
    }
    check(close(c.csm.state_yaw_dot_d_filter_b(0),1600.*h*h*yaw),"three-tick command propagation first state");
    check(close(c.csm.state_yaw_dot_d_filter_b(1),0.),"three-tick command propagation second state");
    c.compute_u1_eta_d();
    check(close(c.cim.eta_rot_acceleration_d_b(2),375.*1600.*h*h*yaw),"three-tick acceleration output");
    std::cout<<(failures?"FAIL":"PASS")<<": "<<checks<<" checks; "<<failures<<" failures\n";
    return failures?1:0;
}
