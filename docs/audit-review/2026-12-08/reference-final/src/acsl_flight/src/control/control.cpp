/***********************************************************************************************************************
 * Copyright (c) 2024 Giri M. Kumar, Mattia Gramuglia, Andrea L'Afflitto. All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 * 
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 *    disclaimer.
 * 
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 *    following disclaimer in the documentation and/or other materials provided with the distribution.
 * 
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 *    products derived from this software without specific prior written permission.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS “AS IS” AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 **********************************************************************************************************************/

/***********************************************************************************************************************
 * File:        control.cpp
 * Author:      Giri Mugundan Kumar
 * Date:        April 12, 2024
 * For info:    Andrea L'Afflitto 
 *              a.lafflitto@vt.edu
 * 
 * Description: Contorl node definition. Runs all the control algorithms. Adds as a hub for all the control actions.
 * 
 * GitHub:    https://github.com/andrealaffly/ACSL-flightstack-winged
 **********************************************************************************************************************/

#include "control.hpp"

namespace _control_
{
    /***********************************************************************************************/
    /*                                  NODE CONSTRUCTOR                                           */
    /***********************************************************************************************/
    controlNode::controlNode(vehicle_states* d, flight_params* p, const std::string & global_log_dir, ClockNow now)
    : rclcpp::Node("control_node"),
      now_(std::move(now)),
      activation_(p->arm_time, p->start_time, p->end_time, p->odometry_initialization.odometry_timeout_s),
      vehicle_ptr(d), flight_params_ptr(p), controller_(p, global_log_dir)
    {

        using std::placeholders::_1;

        /// Declare the parameter for the control period in milliseconds
        // -> Read in the flight_main.cpp functon and passed to this file throught the flight_bridge.
        std::chrono::milliseconds duration(flight_params_ptr->controller_rate);
        /// Create the timer for the controller and declare it to run at the CONTROL_RATE specified in
        /// flight_main_params.json
        control_timer_ = this->create_wall_timer(duration, std::bind(&controlNode::run, this));

        /// Creation of the actuator motors publisher
        publisher_actuator_motors_ = create_publisher<px4_msgs::msg::ActuatorMotors>(
            "/fmu/in/actuator_motors",
            10);

        /// Creation of the vehicle command publisher
        publisher_vehicle_command_ = create_publisher<px4_msgs::msg::VehicleCommand>(
            "/fmu/in/vehicle_command",
            10);

        /// Creation of the offboard control mode publisher
        publisher_offboard_control_mode_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
            "/fmu/in/offboard_control_mode",
            10);


        /// Get the initial time stamp after the setup is done for more accuracy
        timestamp_initial_ = now_();

        /// Print that control node started at initial timestamp
        RCLCPP_INFO(this->get_logger(), "Control mission clock started (steady clock).");
    }

    /***********************************************************************************************/
    /*                                  HELPER FUNCTIONS                                           */
    /***********************************************************************************************/
    /// Funtion that updates the current time when called.
    void controlNode::updateCurrentTime(){
        // Udpate local time
        time_current_ = std::chrono::duration<double>(
            now_() - timestamp_initial_).count();

        // Update the time in the vehicle object
        vehicle_ptr->set_controltime(time_current_);

        // Output the time to the screen
        FLIGHTSTACK_INFO_STREAM_NO_TAG("t:", time_current_, 1000);

    }

    void controlNode::publish_vehicle_command(uint16_t command, float param1, float param2)
    {
        /// Construct the message
        px4_msgs::msg::VehicleCommand msg{};

        // -> Package the vehicle command 
        // -> defines for this are found in control.hpp
        msg.param1 = param1;
        msg.param2 = param2;
        msg.command = command;
        msg.target_system = TARGET_SYSTEM;
        msg.target_component = TARGET_COMPONENT;
        msg.source_system = SOURCE_SYSTEM;
        msg.source_component = SOURCE_COMPONENT;
        msg.from_external = FROM_EXTERNAL_BOOL;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

        // -> Publish the message
        publisher_vehicle_command_->publish(msg);
    }

    /// Function to arm the vehicle
    void controlNode::arm()
    {
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, ARM_ACSL_VEH);

        RCLCPP_INFO(this->get_logger(), "Arm command sent");
    }

    /// Function to disarm the vehicle
    void controlNode::disarm()
    {
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, DISARM_ACSL_VEH);

        if(!disarm_info_bool_) { RCLCPP_INFO(this->get_logger(), "Disarm command send"); disarm_info_bool_ = true;}
    }

    /// Function to publish offboard control mode
    void controlNode::publish_offboard_control_mode()
    {
        /// Construct the message
        px4_msgs::msg::OffboardControlMode msg{};

        // -> Package the offboard control mode
        // -> defines for this are found in px4_defines.hpp
        msg.position = OFFBOARD_POS_CTRL_BOOL;
        msg.velocity = OFFBOARD_VEL_CTRL_BOOL;
        msg.acceleration = OFFBOARD_ACCEL_CTRL_BOOL;
        msg.attitude = OFFBOARD_ATT_CTRL_BOOL;
        msg.body_rate = OFFBOARD_BODY_RATE_CTRL_BOOL;
        msg.thrust_and_torque = OFFBOARD_THRST_TRQ_CTRL_BOOL;
        msg.direct_actuator = OFFBOARD_DIRECT_ACT_CTRL_BOOL;
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;

        // -> publish the message
        publisher_offboard_control_mode_->publish(msg);
    }

    /// Function to publish motor thrust commands
    void controlNode::publish_actuator_motors(const float t1,
                                              const float t2,
                                              const float t3,
                                              const float t4,
                                              const float t5,
                                              const float t6,
                                              const float t7,
                                              const float t8)
    {
        /// Construct the message
        px4_msgs::msg::ActuatorMotors msg{};
        
        // -> Package the message
        msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;        
        msg.control[0] = t1;
        msg.control[1] = t2;
        msg.control[2] = t3;
        msg.control[3] = t4;
        msg.control[4] = t5;
        msg.control[5] = t6;
        msg.control[6] = t7;
        msg.control[7] = t8;        
        msg.reversible_flags = 0;
        
        // -> publish the message   
        publisher_actuator_motors_->publish(msg);
    }

    double controlNode::get_rk4_timestep()
    {
        // Convert to ms by multiplying with 1e-3
        return flight_params_ptr->controller_rate*0.001;
    }

    float controlNode::get_min_thrust()
    {
        return flight_params_ptr->min_thrust_after_arm;
    }

    float controlNode::get_zero_thrust()
    {
        return MOTOR_ZERO_THRUST;
    }


    /***********************************************************************************************/
    /*                                  MAIN CONTROL LOOP                                          */
    /***********************************************************************************************/
    /// Definition of the run loop
    void controlNode::run()
    {
        updateCurrentTime();
        const auto state = vehicle_ptr->snapshot();
        const auto& cfg = flight_params_ptr->odometry_initialization;
        const bool healthy = state.usable(now_(), cfg.odometry_timeout_s);
        // Moving/repositioning the aircraft after reference capture requires a
        // restart rather than arming with an unintended initial displacement.
        const auto norm3 = [](double x, double y, double z) { return std::sqrt(x*x + y*y + z*z); };
        const bool arm_ready = healthy &&
            norm3(state.x, state.y, state.z) <= cfg.max_position_change_m &&
            norm3(state.vx, state.vy, state.vz) <= cfg.max_linear_speed_m_s &&
            norm3(state.rollspeed, state.pitchspeed, state.yawspeed) <= cfg.max_angular_speed_rad_s;
        switch (activation_.step(time_current_.load(), healthy, arm_ready)) {
        case FlightAction::Prearm:
            // PX4 requires a stream of offboard heartbeats before mode entry.
            publish_offboard_control_mode();
            publish_actuator_motors(0, 0, 0, 0, 0, 0, 0, 0);
            break;
        case FlightAction::Arm:
            publish_offboard_control_mode();
            publish_actuator_motors(0, 0, 0, 0, 0, 0, 0, 0);
            publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE,
                                    ENABLE_CUSTOM_MODE, CUSTOM_MAIN_MODE_OFFBOARD);
            arm();
            break;
        case FlightAction::Idle: {
            publish_offboard_control_mode();
            const auto idle = [this](int motor) {
                if constexpr (_config_param_::PUBLISH_ACTUATOR)
                    return motor <= motors_in_use ? get_min_thrust() : get_zero_thrust();
                return get_zero_thrust();
            };
            publish_actuator_motors(idle(1), idle(2), idle(3), idle(4),
                                    idle(5), idle(6), idle(7), idle(8));
            break;
        }
        case FlightAction::Control:
            compute_and_publish_control(state); // the SAME validated snapshot
            break;
        case FlightAction::Disarm:
        case FlightAction::Finished:
            // Preserve the existing normal-completion disarm retries.
            publish_actuator_motors(0, 0, 0, 0, 0, 0, 0, 0);
            disarm();
            break;
        case FlightAction::Abort:
            report_initialization_fault();
            // Do not continue stale direct-actuator commands, or force an
            // airborne disarm. Stop heartbeat too: PX4 offboard-loss takeover.
            break;
        }
    }

    void controlNode::report_initialization_fault()
    {
        if (!initialization_fault_reported_) {
            RCLCPP_ERROR(get_logger(),
                "Mission inhibited/aborted: reference, fresh odometry or activation timing invalid. "
                "No automatic restart. Offboard publications stopped; if armed, PX4 offboard-loss action applies.");
            initialization_fault_reported_ = true;
        }
    }

    /***********************************************************************************************/
    /*                                  CONTROL COMPUTATION                                        */
    /***********************************************************************************************/
    // Add your controller to the switch case statement and the controllers can be picked in the flight_main_params.json
    void controlNode::compute_and_publish_control(const vehicle_state_snapshot& state)
    {
        try {
            // Update the states and trajectories and compute some matrices.
            controller_.update(time_current_.load(),
                               state.x,
                               state.y,
                               state.z,
                               state.vx,
                               state.vy,
                               state.vz,
                               state.q0,
                               state.q1,
                               state.q2,
                               state.q3,
                               state.roll,
                               state.pitch,
                               state.yaw,
                               state.rollspeed,
                               state.pitchspeed,
                               state.yawspeed);

            // Process the dynamics and do the integration.
            controller_.run(get_rk4_timestep());
        } catch (const std::exception& error) {
            // YAW-04: a partial initialization must never publish or restart.
            activation_.abort();
            RCLCPP_ERROR(get_logger(), "Controller activation/execution failed: %s", error.what());
            report_initialization_fault();
            return;
        }

        // A reset or stalled solver may invalidate the input while computing.
        // Never publish control computed from expired or superseded-frame data.
        const auto latest = vehicle_ptr->snapshot();
        const auto now = now_();
        const double timeout = flight_params_ptr->odometry_initialization.odometry_timeout_s;
        if (!state.usable(now, timeout) || !latest.usable(now, timeout) ||
            state.reference_timestamp != latest.reference_timestamp) {
            activation_.abort();
            report_initialization_fault();
            return;
        }

        // Publish the command if you set it to publish
        publish_offboard_control_mode();
        if constexpr (_config_param_::PUBLISH_ACTUATOR)
        {
            std::array<float, 8> motors = {controller_.get_t1(), controller_.get_t2(), controller_.get_t3(),
                                           controller_.get_t4(), controller_.get_t5(), controller_.get_t6(),
                                           controller_.get_t7(), controller_.get_t8()};

            // Emulated motor failure, timed from takeoff (= start of the trajectory at start_time)
            const double time_after_takeoff = time_current_ - flight_params_ptr->start_time;
            if (applyMotorFailure(flight_params_ptr->motor_failure, time_after_takeoff, motors) &&
                !motor_failure_reported_) {
                FLIGHTSTACK_WARNING("Emulated motor failure active. Motor:", flight_params_ptr->motor_failure.motor_id);
                motor_failure_reported_ = true;
            }

            publish_actuator_motors(motors[0], motors[1], motors[2], motors[3],
                                    motors[4], motors[5], motors[6], motors[7]);
        }
        else
        {
            publish_actuator_motors(get_zero_thrust(), 
                                    get_zero_thrust(), 
                                    get_zero_thrust(), 
                                    get_zero_thrust(), 
                                    get_zero_thrust(), 
                                    get_zero_thrust(), 
                                    get_zero_thrust(), 
                                    get_zero_thrust());
        }
    }
    

}   // namespace _control_
