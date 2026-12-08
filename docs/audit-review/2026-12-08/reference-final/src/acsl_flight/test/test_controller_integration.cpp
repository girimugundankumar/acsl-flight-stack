// SPDX-License-Identifier: BSD-3-Clause
// Compiled with each actual controller by run_integration_tests.py.
#include <complex>
#include <iostream>
#include <limits>
#include <stdexcept>
static unsigned checks=0;
static void require(bool ok,const char* why) {
  ++checks; if(!ok) throw std::runtime_error(why);
}
static double distance(const State& a,const State& b) {
  double e=0.; for(std::size_t i=0;i<a.size();++i) e=std::max(e,std::abs(a[i]-b[i])); return e;
}
static bool finite(const State& s) {
  for(double v:s) if(!std::isfinite(v))return false; return true;
}
static void update(Controller& c,double t) {
  const Eigen::Quaterniond q(Eigen::AngleAxisd(.13,Eigen::Vector3d::UnitZ())*
                             Eigen::AngleAxisd(-.04,Eigen::Vector3d::UnitY())*
                             Eigen::AngleAxisd(.03,Eigen::Vector3d::UnitX()));
  c.update(t,.01,-.02,-1.,.03,-.02,.01,q.w(),q.x(),q.y(),q.z(),.03,-.04,.13,.02,-.01,.03);
}
int main() { try {
  int restored=7;
  try { _integration_stage_::ScopedRestore guard(restored); restored=9; throw std::runtime_error("trial"); }
  catch(const std::runtime_error&) {}
  require(restored==7,"stage working storage restored on exception");
  boost::array<double,1> tiny{}; Eigen::Vector2d pair=Eigen::Vector2d::Ones();
  int index=0; bool bounds=false;
  try { _utilities_::assignElementsToDxdt(pair,tiny,index); } catch(const std::out_of_range&) { bounds=true; }
  require(bounds && index==0,"oversized derivative block rejected without truncation");
  bounds=false;
  try { _utilities_::assignElementsToMembers(pair,tiny,index); } catch(const std::out_of_range&) { bounds=true; }
  require(bounds && index==0,"oversized state block rejected before access");
  flight_params params{};
  params.traj_params.waypoint_times_={0.,20.}; params.traj_params.num_waypts=2;
  params.traj_params.piecewise_polynomial_coefficients_=std::vector<std::vector<double>>(3,std::vector<double>(8,0.));
  params.traj_params.piecewise_polynomial_coefficients_[2][7]=-1.;
  params.start_time=0.; params.landing_start_time=30.; params.landing_end_time=34.; params.end_time=35.;
  Controller c(&params,"integration-no-logging");
  update(c,0.);
  c.run(.0001);
  update(c,.0001);
  const auto committed=c.y;
  const auto members=packed(c);
  const auto output=c.cim.u;
  const double tick_time=c.cim.t;
#if DIRECT
  const auto direct_before=c.direct_mrac.state();
#endif
#if HYBRID
  const auto resets=c.cim.number_of_hybrid_resets;
  const auto outer_time=c.onm.t_solve;
  const auto inner_time=c.inm.t_solve;
#endif
  State a=c.y,da{},db{},again{};
  // YAW-04 seeds filters at equilibrium. Excite the test's trial state so
  // this remains a nontrivial integration-order test after startup is fixed.
  a[0]+=.007; a[1]-=.008;
  State b=a;
  b[0]+=.012; b[1]-=.018;
  c.model(a,da,tick_time);
  c.model(b,db,tick_time+.0007);
  c.model(a,again,tick_time+.0002);
  require(finite(da)&&finite(db),"finite RHS for nontrivial stage states");
  require(distance(da,again)<1.e-12,"RHS independent of previous trial state and held stage time");
  require(distance(c.y,committed)==0. && distance(packed(c),members)==0.,"trial evaluations do not commit packed/member state");
  require((c.cim.u-output).norm()==0. && c.cim.t==tick_time,"trial evaluation preserves output and sample time");
#if DIRECT
  require((c.direct_mrac.state().reference_rate-direct_before.reference_rate).norm()==0.,"trial RHS does not advance direct MRAC");
  require((c.direct_mrac.state().delta_kx-direct_before.delta_kx).norm()==0.,"trial RHS preserves direct gains");
#endif
#if HYBRID
  require(c.cim.number_of_hybrid_resets==resets && c.onm.t_solve==outer_time && c.inm.t_solve==inner_time,"no resets or optimizer solves in RK stages");
#endif
  // True held inputs survive, stale derived derivatives must not be consumed.
  const auto working=c.cim;
  poison_cache(c);
  c.model(a,again,tick_time);
  require(finite(again) && distance(again,da)<1.e-10,"RHS recomputed after poisoning cached derivatives");
  c.cim=working;

#if PLAIN_NMPC
  require(distance(da,db)==0.,"NMPC integral derivative correctly independent of integral state");
  State exact=a;
  for(std::size_t i=0;i<a.size();++i)exact[i]+=.007*da[i];
  c.rk4.do_step([&](const State& x,State& d,double t){c.model(x,d,t);},a,tick_time,.007);
  require(distance(a,exact)<1.e-14,"held-error integral has exact constant-RHS increment");
#else
  // Independent analytic check: the first filter's forcing does not depend on
  // that filter's state. Freeze other states to isolate x_dot=A*x+b exactly.
#if GEOMETRIC_FILTER
  const Eigen::Matrix2d A=c.cip.A_filter_mu;
#else
  const Eigen::Matrix2d A=FIXED_FILTER_A;
#endif
  const Eigen::Vector2d delta(b[0]-a[0],b[1]-a[1]);
  require((Eigen::Vector2d(db[0]-da[0],db[1]-da[1])-A*delta).norm()<1.e-10,"first-filter derivative uses supplied stage state");
#if QUADM_PID
  require((Eigen::Vector2d(db[4]-da[4],db[5]-da[5])-_quadm_::B_filter_roll_dot_ref*(_quadm_::C_filter_roll_ref*delta)(0)).norm()<1.e-10,
          "acceleration-filter forcing uses this stage's rate output");
#endif
  const Eigen::Vector2d x0(a[0],a[1]);
  const Eigen::Vector2d forcing=Eigen::Vector2d(da[0],da[1])-A*x0;
  const Eigen::Vector2d equilibrium=-A.inverse()*forcing;
  const double T=.01, mu=A.trace()/2.;
  const Eigen::Matrix2d B=A-mu*Eigen::Matrix2d::Identity();
  const std::complex<double> z=std::sqrt(std::complex<double>(mu*mu-A.determinant(),0.));
  const auto scale=std::abs(z)<1.e-12 ? std::complex<double>(T,0.) : std::sinh(z*T)/z;
  const Eigen::Matrix2d expA=(std::exp(mu*T)*(std::cosh(z*T)*Eigen::Matrix2cd::Identity()+scale*B.cast<std::complex<double>>())).real();
  const Eigen::Vector2d exact=equilibrium+expA*(x0-equilibrium);
  auto solve_filter=[&](int steps) {
    State s=a;
    auto rhs=[&](const State& trial,State& d,double t) {
      c.model(trial,d,t);
      for(std::size_t j=2;j<d.size();++j)d[j]=0.;
    };
    for(int n=0;n<steps;++n) {
#if CASH_KARP
      c.rk54.do_step(rhs,s,tick_time+n*T/steps,T/steps);
#else
      c.rk4.do_step(rhs,s,tick_time+n*T/steps,T/steps);
#endif
    }
    return (Eigen::Vector2d(s[0],s[1])-exact).norm();
  };
  const double e1=solve_filter(1),e2=solve_filter(2),e4=solve_filter(4);
  require(std::isfinite(e1+e2+e4) && e1>1.e-12,"nontrivial analytic convergence case");
#if CASH_KARP
  require(e1/e2>20. && e2/e4>20.,"Cash-Karp fifth-order convergence against analytic filter solution");
#else
  require(e1/e2>12. && e2/e4>12.,"RK4 fourth-order convergence against analytic filter solution");
#endif
  std::cout<<"analytic filter errors "<<e1<<", "<<e2<<", "<<e4<<"; ratios "<<e1/e2<<", "<<e2/e4<<"\n";
#endif

  // Invalid steps must fail before control math, resets, solves or mutation.
  for(double h:{0.,-.001,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
    bool rejected=false; try{c.run(h);}catch(const std::invalid_argument&){rejected=true;}
    require(rejected && distance(c.y,committed)==0.,"invalid step rejected before state update");
  }
  // Exercise full production update/run repeatedly, rather than only model().
  for(int n=1;n<=10;++n) {
    update(c,n*.0001); c.run(.0001);
    require(finite(c.y)&&c.cim.u.allFinite(),"finite state and output in repeated actual run");
  }
  std::cout<<"PASS integration "<<CONTROLLER_LABEL<<": "<<checks<<" checks\n";
} catch(const std::exception& e) {
  std::cerr<<"FAIL integration "<<CONTROLLER_LABEL<<": "<<e.what()<<"\n";return 1;
}}
