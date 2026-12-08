// SPDX-License-Identifier: BSD-3-Clause
// Tests the production frame/snapshot/activation code, without ROS or motors.
#include "control_frame.hpp"
#include "flight_activation.hpp"
#include <atomic>
#include <iostream>
#include <limits>
#include <random>
#include <thread>

using namespace _read_pix_;
using namespace _control_;
using Clock = vehicle_state_snapshot::Clock;
static unsigned checks = 0, suites = 0;
static void require(bool condition, const char* label) {
    ++checks;
    if (!condition) throw std::runtime_error(label);
}
static void near(double a, double b, const char* label, double tolerance = 1.e-10) {
    require(std::abs(a-b) <= tolerance, label);
}
static Eigen::Matrix3d rz(double a) {
    Eigen::Matrix3d r;
    r << std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a), 0, 0, 0, 1;
    return r;
}
static Eigen::Quaterniond rpy(double r, double p, double y) {
    return Eigen::Quaterniond(Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()));
}
static Eigen::Quaterniond rotation(const vehicle_state_snapshot& s) {
    return Eigen::Quaterniond(s.q0, s.q1, s.q2, s.q3);
}
static Eigen::Vector3d position(const vehicle_state_snapshot& s) { return {s.x, s.y, s.z}; }
static Eigen::Vector3d velocity(const vehicle_state_snapshot& s) { return {s.vx, s.vy, s.vz}; }
static Eigen::Matrix3d skew(const Eigen::Vector3d& w) {
    Eigen::Matrix3d m;
    m << 0, -w.z(), w.y(), w.z(), 0, -w.x(), -w.y(), w.x(), 0;
    return m;
}
static FrameInitializationOptions options() {
    FrameInitializationOptions o;
    o.stable_window_s = .1;
    o.odometry_timeout_s = .1;
    o.min_samples = 3;
    return o;
}
struct Rig {
    FrameInitializationOptions cfg = options();
    ControlFrame frame;
    OdometryInput in;
    vehicle_state_snapshot out;
    Clock::time_point now = Clock::time_point(std::chrono::seconds(100));
    Rig(bool zero = true) : frame(cfg, zero) {
        in.pose_frame = 1; in.velocity_frame = 1;
        in.timestamp = in.timestamp_sample = 1000000;
        in.position = Eigen::Vector3d(7, -3, 2);
    }
    bool step(double dt = .05) {
        now += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt));
        in.timestamp += static_cast<uint64_t>(dt * 1.e6);
        in.timestamp_sample = in.timestamp;
        return frame.process(in, now, out);
    }
    void capture() {
        for (int i = 0; i < 5; ++i) step();
        require(out.valid && out.reference_ready, "reference captured");
    }
};
template<class F> static void suite(const char* name, F f) {
    f(); ++suites; std::cout << "PASS " << name << '\n';
}

int main() {
    try {
        suite("heading sweep preserves tilt, body rates and torque sign", [] {
            constexpr double d = 3.141592653589793 / 180.;
            for (double heading : {-180., -150., -120., -90., -60., -30., 0., 30., 60., 90., 120., 150., 180.}) {
                for (double roll : {-20., 0., 10., 20.}) for (double pitch : {-15., 0., 10.}) {
                    Rig r;
                    r.in.orientation = rpy(roll*d, pitch*d, heading*d);
                    r.in.velocity = Eigen::Vector3d(.02, .01, -.01);
                    r.in.omega_body = Eigen::Vector3d(.01, -.02, .03);
                    r.capture();
                    near(r.out.roll, roll*d, "initial roll retained");
                    near(r.out.pitch, pitch*d, "initial pitch retained");
                    near(r.out.yaw, 0., "initial heading zero");
                    near(r.out.rollspeed, .01, "roll rate retained");
                    near(r.out.pitchspeed, -.02, "pitch rate retained");
                    near(r.out.yawspeed, .03, "yaw rate retained");
                    require((velocity(r.out)-rz(-heading*d)*r.in.velocity).norm()<1.e-12, "velocity rotated at capture");
                    require(position(r.out).norm()<1.e-12, "position zero at capture");
                    require(rotation(r.out).angularDistance(rpy(r.out.roll,r.out.pitch,r.out.yaw))<1.e-12,
                            "quaternion and Euler agree at capture");
                    r.in.orientation = rpy(10*d, 0., heading*d);
                    r.in.omega_body.setZero();
                    r.step();
                    near(r.out.roll, 10*d, "postcapture roll not reversed");
                    near(r.out.pitch, 0., "postcapture roll not mixed into pitch");
                    const auto R = rotation(r.out).toRotationMatrix();
                    Eigen::Vector3d xi = Eigen::Vector3d::Zero();
                    const double weights[3] = {2.,2.4,3.5};
                    for (int i=0;i<3;++i) {
                        Eigen::Vector3d e = Eigen::Vector3d::Unit(i);
                        xi += (weights[i]*e).cross(R*e);
                    }
                    require(-62.*xi.x()<0., "MRAC proportional roll correction retains sign");
                }
            }
        });
        suite("1000 randomized frame and rigid-body invariants", [] {
            std::mt19937 rng(20261207);
            std::uniform_real_distribution<double> a(-1.,1.);
            for (int i=0; i<1000; ++i) {
                Rig r;
                double psi=3.14*a(rng);
                r.in.orientation = rpy(.6*a(rng), .6*a(rng), psi);
                r.capture();
                auto origin = r.in.position;
                auto reference = r.out.reference_timestamp;
                r.in.orientation = rpy(.9*a(rng), 1.1*a(rng), 3.14*a(rng));
                r.in.position += Eigen::Vector3d(a(rng),a(rng),a(rng));
                r.in.velocity = Eigen::Vector3d(a(rng),a(rng),a(rng));
                r.in.omega_body = Eigen::Vector3d(a(rng),a(rng),a(rng));
                r.step();
                Eigen::Matrix3d Q=rz(-psi), R=r.in.orientation.toRotationMatrix();
                Eigen::Matrix3d Rc=rotation(r.out).toRotationMatrix();
                require((Rc-Q*R).norm()<1.e-12, "left world rotation");
                require((position(r.out)-Q*(r.in.position-origin)).norm()<1.e-12, "origin and position");
                require((Rc.transpose()*velocity(r.out)-R.transpose()*r.in.velocity).norm()<1.e-12, "body velocity invariant");
                require((Q*Eigen::Vector3d::UnitZ()-Eigen::Vector3d::UnitZ()).norm()<1.e-12, "gravity invariant");
                require((Q*R*skew(r.in.omega_body)-Rc*skew(r.in.omega_body)).norm()<1.e-12, "body rate kinematics");
                require(r.out.reference_timestamp==reference, "reference never overwritten");
                require(rotation(r.out).angularDistance(rpy(r.out.roll,r.out.pitch,r.out.yaw))<1.e-12,
                        "quaternion and Euler agree after capture");
                near(rotation(r.out).norm(), 1., "unit quaternion");
            }
        });
        suite("world mode and NED/FRD/body velocity combinations", [] {
            for (bool zero : {false,true}) for (int pose : {1,2}) for (bool body : {false,true}) {
                Rig r(zero);
                r.in.pose_frame=static_cast<uint8_t>(pose);
                r.in.velocity_frame=static_cast<uint8_t>(body?3:pose);
                r.in.orientation=rpy(.2,.1,1.2);
                r.capture();
                r.in.position += Eigen::Vector3d(1,2,3);
                r.in.velocity=Eigen::Vector3d(.5,-.4,.3);
                r.step();
                Eigen::Matrix3d Q=rz(zero?-1.2:0.);
                Eigen::Vector3d expected_v=r.in.velocity;
                if (body) expected_v=r.in.orientation*expected_v;
                require((position(r.out)-Q*Eigen::Vector3d(1,2,3)).norm()<1.e-12, "position axes");
                require((velocity(r.out)-Q*expected_v).norm()<1.e-12, "velocity declared frame");
                near(r.out.yaw,zero?0.:1.2,"mode heading");
            }
            FrameInitializationOptions cfg;
            require(cfg.zero_heading(true,false)&&cfg.zero_heading(false,true), "auto vision modes");
            require(!cfg.zero_heading(false,false), "auto GPS preserves yaw");
            cfg.control_frame="world"; require(!cfg.zero_heading(true,true),"explicit world");
            cfg.control_frame="startup_heading"; require(cfg.zero_heading(false,false),"explicit heading");
        });
        suite("stationarity, continuity and capture timing", [] {
            Rig r; r.in.velocity.x()=1.;
            for (int i=0;i<10;++i) r.step();
            require(!r.out.reference_ready,"moving input does not capture");
            r.in.velocity.setZero();
            r.step(); require(!r.out.reference_ready,"first stationary sample not ready");
            r.step(.3); require(!r.out.reference_ready,"gap resets window");
            r.capture();
            Rig tilt;
            tilt.in.orientation=rpy(0.,1.56,0.);
            for (int i=0;i<10;++i) tilt.step();
            require(!tilt.out.reference_ready,"near vertical heading capture inhibited");
            Rig drift;
            for (int i=0;i<10;++i) { drift.in.position.x()+=.1; drift.step(); }
            require(!drift.out.reference_ready,"position drift resets window");
            Rig attitude;
            for (int i=0;i<10;++i) { attitude.in.orientation=rpy(0.,0.,.2*i); attitude.step(); }
            require(!attitude.out.reference_ready,"attitude drift resets window");
            Rig burst;
            for (int i=0;i<100;++i) {
                burst.in.timestamp += 50000; burst.in.timestamp_sample=burst.in.timestamp;
                burst.frame.process(burst.in,burst.now,burst.out);
            }
            require(!burst.out.reference_ready,"buffered burst cannot satisfy steady acquisition duration");
        });
        suite("invalid data rejected; unit normalization and recovery", [] {
            for (int kind=0;kind<11;++kind) {
                Rig r; r.capture(); auto good=r.in;
                if(kind==0) r.in.orientation.coeffs().setZero();
                if(kind==1) r.in.orientation.w()=std::numeric_limits<double>::quiet_NaN();
                if(kind==2) r.in.position.x()=std::numeric_limits<double>::infinity();
                if(kind==3) r.in.velocity.y()=std::numeric_limits<double>::quiet_NaN();
                if(kind==4) r.in.omega_body.z()=std::numeric_limits<double>::infinity();
                if(kind==5) r.in.velocity_frame=0;
                if(kind==6) r.in.velocity_frame=2; // NED pose / unrelated FRD world velocity
                if(kind==7) r.in.orientation.coeffs()*=2.;
                r.in.timestamp+=50000; r.in.timestamp_sample=r.in.timestamp;
                if(kind==8) r.in.timestamp_sample=r.in.timestamp+1;
                if(kind==9) r.in.timestamp_sample=r.in.timestamp-200000;
                if(kind==10) r.in.timestamp=0;
                r.now+=std::chrono::milliseconds(50);
                r.frame.process(r.in,r.now,r.out);
                require(!r.out.valid,"invalid sample cannot be used");
                r.in=good; r.in.timestamp+=100000; r.in.timestamp_sample=r.in.timestamp;
                r.now+=std::chrono::milliseconds(50);
                r.frame.process(r.in,r.now,r.out);
                require(r.out.valid,"valid sample can recover without recapturing");
            }
            Rig r;
            r.in.orientation=rpy(.2,.3,.4);
            r.in.orientation.coeffs()*=1.02;
            r.capture(); near(rotation(r.out).norm(),1.,"normalization");
        });
        suite("duplicate and out-of-order samples do not refresh freshness", [] {
            Rig r; r.capture();
            auto received=r.out.received_at;
            r.now+=std::chrono::seconds(1);
            require(!r.frame.process(r.in,r.now,r.out),"duplicate ignored");
            require(r.out.received_at==received,"receipt not refreshed");
            require(!r.out.usable(r.now,r.cfg.odometry_timeout_s),"duplicate stream becomes stale");
            r.in.timestamp_sample-=1000;
            require(!r.frame.process(r.in,r.now,r.out),"old sample ignored");
        });
        suite("estimator/frame resets latch after capture and restart acquisition before capture", [] {
            for (bool frame_change : {false,true}) {
                Rig r; r.capture();
                if(frame_change) { r.in.pose_frame=2; r.in.velocity_frame=2; }
                else ++r.in.reset_counter;
                r.step(); require(r.out.reference_fault&&!r.out.valid,"reset latched");
                r.in.pose_frame=1; r.in.velocity_frame=1; r.in.reset_counter=0;
                r.step(); require(r.out.reference_fault&&!r.out.valid,"no automatic reframe");
            }
            Rig early;
            early.step();
            early.in.reset_counter=1;
            early.in.timestamp=1000; early.in.timestamp_sample=1000;
            early.capture();
            require(!early.out.reference_fault,"pre-capture reset starts new window");
        });
        suite("snapshot freshness and legacy API cannot fake readiness", [] {
            vehicle_states v;
            auto s=v.snapshot();
            require(!s.usable(Clock::now(),.25),"default state not usable");
            Rig r; r.capture(); v.publish_snapshot(r.out);
            require(v.snapshot().usable(r.now,.1),"published snapshot usable");
            require(!v.snapshot().usable(r.now+std::chrono::seconds(1),.1),"old snapshot unusable");
            require(!v.snapshot().usable(r.now-std::chrono::seconds(1),.1),"negative age unusable");
            v.set_x(5);
            require(!v.snapshot().valid&&!v.snapshot().reference_ready,"legacy writes invalidate readiness");
            v.set_controltime(2.5); near(v.get_controltime(),2.5,"independent mission clock");
        });
        suite("concurrent coherent publication", [] {
            vehicle_states v;
            std::atomic<bool> finished{false}, bad{false};
            auto reader=[&] {
                while(!finished.load()) {
                    auto s=v.snapshot();
                    if(s.valid && (s.x!=s.y || s.x!=s.z || s.x!=s.vx ||
                        s.pixhawktime!=static_cast<uint64_t>(s.x) ||
                        s.sample_time!=s.pixhawktime)) bad=true;
                }
            };
            std::thread a(reader), b(reader);
            for(uint64_t i=1;i<=50000;++i) {
                vehicle_state_snapshot s;
                s.valid=true; s.x=s.y=s.z=s.vx=static_cast<double>(i);
                s.pixhawktime=s.sample_time=i; v.publish_snapshot(s);
            }
            finished=true; a.join(); b.join();
            require(!bad,"no mixed sample observed");
        });
        suite("activation gates, no late launch, terminal and fault behavior", [] {
            const auto prime=[](FlightActivation& a) {
                for(int i=0;i<=10;++i) a.step(i*.1,true,true);
            };
            FlightActivation g(1.1,1.5,2.,.25);
            require(g.step(0.,false,false)==FlightAction::Prearm,"prearm waits");
            prime(g);
            require(g.step(1.1,true,true)==FlightAction::Arm,"arm on fresh captured state");
            require(g.step(1.2,true,true)==FlightAction::Idle,"idle after arm");
            require(g.step(1.4,true,true)==FlightAction::Idle,"idle before start");
            require(g.step(1.5,true,true)==FlightAction::Control,"activation at start");
            require(g.step(1.7,true,true)==FlightAction::Control,"control");
            require(g.step(1.9,true,true)==FlightAction::Control,"control before end");
            require(g.step(2.,true,true)==FlightAction::Disarm,"normal completion");
            require(g.step(2.1,false,false)==FlightAction::Finished,"completed remains completed");
            for (bool healthy : {false,true}) {
                FlightActivation f(1.1,1.5,2.,.25);
                prime(f);
                require(f.step(1.1,healthy,false)==FlightAction::Abort,"missing or moving state blocks arm");
                require(f.step(1.2,true,true)==FlightAction::Abort,"abort never auto resumes");
            }
            FlightActivation late(1.1,1.5,2.,.25);
            late.step(0.,true,true);
            require(late.step(1.6,true,true)==FlightAction::Abort,"late launch inhibited");
            FlightActivation stale(1.1,1.5,2.,.25);
            prime(stale); stale.step(1.1,true,true);
            require(stale.step(1.2,false,false)==FlightAction::Abort,"invalid after arm aborts");
            FlightActivation stall(1.1,1.5,2.,.25);
            prime(stall); stall.step(1.1,true,true);
            require(stall.step(1.5,true,true)==FlightAction::Abort,"timer stall aborts despite fresh sample");
            FlightActivation stream(1.1,1.5,2.,.25);
            require(stream.step(1.1,true,true)==FlightAction::Abort,"missing prearm stream blocks arm");
            FlightActivation sparse(1.1,1.5,2.,.25);
            sparse.step(0.,true,true);
            require(sparse.step(1.1,true,true)==FlightAction::Abort,"sparse prearm stream blocks arm");
            FlightActivation clock(1.1,1.5,2.,.25);
            clock.step(.5,true,true);
            require(clock.step(.4,true,true)==FlightAction::Abort,"clock regression blocked");
        });
        suite("configuration validation", [] {
            for(int kind=0;kind<5;++kind) {
                auto c=options();
                if(kind==0) c.control_frame="invalid";
                if(kind==1) c.min_samples=1;
                if(kind==2) c.stable_window_s=0.;
                if(kind==3) c.odometry_timeout_s=std::numeric_limits<double>::quiet_NaN();
                if(kind==4) c.max_attitude_change_rad=4.;
                bool caught=false; try { c.validate(); } catch(const std::invalid_argument&) { caught=true; }
                require(caught,"invalid config rejected");
            }
        });
        std::cout << "PASS " << suites << " suites; " << checks << " checks\n";
        return 0;
    } catch(const std::exception& e) {
        std::cerr << "FAIL after " << checks << " checks: " << e.what() << '\n';
        return 1;
    }
}
