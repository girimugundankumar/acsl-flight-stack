// SPDX-License-Identifier: BSD-3-Clause
// The actual read_pix.cpp and control.cpp are linked. ROS transport and the
// controller are substituted; this verifies wiring, not middleware/flight.
#include "read_pix.hpp"
#include "control.hpp"
#include <iostream>
#include <stdexcept>

using Odom=px4_msgs::msg::VehicleOdometry;
using Motors=px4_msgs::msg::ActuatorMotors;
using Heartbeat=px4_msgs::msg::OffboardControlMode;
using Command=px4_msgs::msg::VehicleCommand;
using Clock=vehicle_state_snapshot::Clock;
static unsigned checks=0, scenarios=0;
static void check(bool yes,const char* msg) { ++checks; if(!yes) throw std::runtime_error(msg); }
static void clear() {
    rclcpp::test::messages<Motors>.clear(); rclcpp::test::messages<Heartbeat>.clear();
    rclcpp::test::messages<Command>.clear(); rclcpp::test::logs.clear();
    test_controller::updates=test_controller::runs=0;
    test_controller::run_hook={};
}
static unsigned arms(bool arm) {
    unsigned count=0;
    for(auto& c:rclcpp::test::messages<Command>)
        if(c.command==Command::VEHICLE_CMD_COMPONENT_ARM_DISARM && c.param1==(arm?1.F:0.F)) ++count;
    return count;
}
struct Mission {
    flight_params params{};
    vehicle_states vehicle;
    Clock::time_point now=Clock::time_point(std::chrono::seconds(100));
    std::unique_ptr<_read_pix_::read_odometryNode> odom;
    std::unique_ptr<_control_::controlNode> control;
    Odom msg;
    int last_tick=-1;
    Mission(double arm_time=2., double start_time=3., double end_time=4.) {
        clear();
        params.arm_time=arm_time; params.start_time=start_time; params.end_time=end_time;
        params.controller_rate=10; params.min_thrust_after_arm=.05;
        params.mocap=true; params.vio=false;
        params.odometry_initialization.stable_window_s=.3;
        params.odometry_initialization.odometry_timeout_s=.25;
        auto clock=[this]{return now;};
        odom=std::make_unique<_read_pix_::read_odometryNode>(&vehicle,&params,clock);
        control=std::make_unique<_control_::controlNode>(&vehicle,&params,"",clock);
        msg.pose_frame=msg.velocity_frame=1;
        msg.position={3.F,-2.F,1.F};
        auto q=Eigen::Quaterniond(Eigen::AngleAxisd(1.3,Eigen::Vector3d::UnitZ())*
            Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitY())*Eigen::AngleAxisd(.1,Eigen::Vector3d::UnitX()));
        msg.q={static_cast<float>(q.w()),static_cast<float>(q.x()),static_cast<float>(q.y()),static_cast<float>(q.z())};
    }
    void tick(int i,bool deliver=true,bool new_sample=true) {
        now=Clock::time_point(std::chrono::seconds(100))+std::chrono::milliseconds(i*10);
        if(deliver) {
            if(new_sample) msg.timestamp=msg.timestamp_sample=1000000+static_cast<uint64_t>(i)*10000;
            rclcpp::test::deliver(msg);
        }
        control->fire_timers(); last_tick=i;
    }
    void through(int n) { for(int i=last_tick+1;i<=n;++i) tick(i); }
};

int main() {
    try {
        // YAW-04: preserve early acquisition and configurable cage/arming times.
        for (const auto timing : {std::array<double,2>{5.,10.}, std::array<double,2>{7.5,12.}}) {
            Mission m(timing[0],timing[1],timing[1]+1.);
            m.through(50);
            const auto capture=m.vehicle.snapshot().reference_timestamp;
            check(capture!=0,"reference captured during early settling");
            m.through(static_cast<int>(timing[0]*100)-1);
            check(arms(true)==0&&test_controller::runs==0,"configurable arm time respected");
            m.tick(static_cast<int>(timing[0]*100));
            check(arms(true)==1,"arm command at configured threshold");
            m.through(static_cast<int>(timing[1]*100)-1);
            check(test_controller::runs==0,"settling continues until configured control start");
            m.tick(static_cast<int>(timing[1]*100));
            check(test_controller::runs==1,"one first run at configured control start");
            check(m.vehicle.snapshot().reference_timestamp==capture,"arming/control preserve acquired frame");
            ++scenarios;
        }
        {
            Mission m; m.through(9);
            const auto q=m.msg.q;
            m.msg.q={0,0,0,0}; m.tick(10); m.msg.q=q;
            for(int i=11;i<=30;++i) m.tick(i,false);
            m.through(300);
            check(arms(true)==1&&test_controller::runs==1,"early invalid/dropped samples recover during settling");
            check(m.vehicle.snapshot().reference_ready,"valid stable window captured after early packet interruption");
            ++scenarios;
        }
        {
            Mission m; m.through(299);
            const auto motors=rclcpp::test::messages<Motors>.size();
            const auto heartbeats=rclcpp::test::messages<Heartbeat>.size();
            test_controller::run_hook=[] { throw std::invalid_argument("startup filter failed"); };
            m.tick(300);
            check(rclcpp::test::messages<Motors>.size()==motors&&
                  rclcpp::test::messages<Heartbeat>.size()==heartbeats,"initialization exception publishes no output");
            test_controller::run_hook={}; m.through(340);
            check(test_controller::runs==1&&arms(false)==0,"initialization failure latches without restart or forced disarm");
            ++scenarios;
        }
        {
            Mission m; m.through(199);
            check(arms(true)==0&&test_controller::runs==0,"no arm/control before configured time");
            const auto s=m.vehicle.snapshot();
            check(s.valid&&s.reference_ready,"callback captured reference");
            check(std::abs(s.roll-.1)<1.e-6&&std::abs(s.pitch-.2)<1.e-6&&std::abs(s.yaw)<1.e-6,
                  "callback preserves tilt and zeros heading coherently");
            m.tick(200); check(arms(true)==1,"one arm at arm time");
            m.tick(201);
            auto idle=rclcpp::test::messages<Motors>.back();
            for(int i=0;i<8;++i) check(std::abs(idle.control[i]-(i<TEST_MOTOR_COUNT?.05F:0.F))<1.e-6F,
                                     "idle uses platform motor count");
            m.through(299); check(test_controller::runs==0,"no control before start");
            m.tick(300); check(test_controller::runs==1,"first valid control at start");
            const auto& x=test_controller::last;
            check(std::abs(x[0]-3.)<1.e-12,"controller time uses mission steady clock");
            check(std::abs(x[11]-.1)<1.e-6&&std::abs(x[12]-.2)<1.e-6&&std::abs(x[13])<1.e-6,
                  "controller receives corrected attitude from snapshot");
            m.through(400); check(arms(false)==1,"normal end disarms once");
            auto calls=test_controller::runs;
            m.tick(401);
            check(test_controller::runs==calls&&arms(false)==2,"terminal disarm retried without reactivation");
            ++scenarios;
        }
        {
            Mission m;
            for(int i=0;i<=210;++i) m.tick(i,false);
            check(arms(true)==0&&test_controller::runs==0,"missing odometry blocks arming");
            m.through(310); check(arms(true)==0,"no delayed launch when odometry recovers");
            ++scenarios;
        }
        {
            Mission m; m.through(150); m.msg.position[0]+=1.F; m.through(210);
            check(arms(true)==0,"reposition after capture blocks arming");
            ++scenarios;
        }
        for(int failure=0;failure<5;++failure) {
            Mission m; m.through(300);
            auto heartbeats=rclcpp::test::messages<Heartbeat>.size();
            auto motors=rclcpp::test::messages<Motors>.size();
            auto calls=test_controller::runs;
            if(failure==0) { ++m.msg.reset_counter; m.tick(301); }
            if(failure==1) { m.msg.pose_frame=m.msg.velocity_frame=2; m.tick(301); }
            if(failure==2) { m.msg.q={0,0,0,0}; m.tick(301); }
            if(failure==3) {
                // Old state can be consumed only within its configured timeout.
                for(int i=301;i<=326;++i) m.tick(i,false);
                heartbeats=rclcpp::test::messages<Heartbeat>.size();
                motors=rclcpp::test::messages<Motors>.size();
                calls=test_controller::runs;
            }
            if(failure==4) {
                test_controller::run_hook=[&]{
                    auto s=m.vehicle.snapshot(); s.valid=false; m.vehicle.publish_snapshot(s);
                };
                m.tick(301);
                ++calls; // computed, but must not be published
            }
            check(rclcpp::test::messages<Heartbeat>.size()==heartbeats,"fault stops heartbeat");
            check(rclcpp::test::messages<Motors>.size()==motors,"fault stops motor publication");
            check(test_controller::runs==calls,"fault path controller calls");
            check(arms(false)==0,"fault never forces an airborne disarm");
            test_controller::run_hook={};
            m.through(340);
            check(rclcpp::test::messages<Motors>.size()==motors,"fault never auto resumes");
            ++scenarios;
        }
        std::cout<<"PASS node adapters: "<<scenarios<<" scenarios; "<<checks
                 <<" checks; "<<TEST_MOTOR_COUNT<<"-motor platform configuration\n";
    } catch(const std::exception& e) {
        std::cerr<<"FAIL adapters: "<<e.what()<<'\n';
        return 1;
    }
}
