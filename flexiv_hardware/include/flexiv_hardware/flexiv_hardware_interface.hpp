/**
 * @file flexiv_hardware_interface.hpp
 * @brief Hardware interface to Flexiv robots for ROS 2 control. Adapted from
 * ros2_control_demos/example_3/hardware/include/ros2_control_demo_example_3/rrbot_system_multi_interface.hpp
 * @copyright Copyright (C) 2016-2024 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#ifndef FLEXIV_HARDWARE__FLEXIV_HARDWARE_INTERFACE_HPP_
#define FLEXIV_HARDWARE__FLEXIV_HARDWARE_INTERFACE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

// ROS
#include <rclcpp/clock.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp_lifecycle/state.hpp>

// ros2_control hardware_interface
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>

#include "flexiv_hardware/visibility_control.h"

// Flexiv
#include "flexiv/rdk/robot.hpp"

#include "flexiv_hardware/cartesian_motion_force_config_node.hpp"
#include "flexiv_hardware/fault_recovery.hpp"
#include "flexiv_hardware/joint_impedance_config_node.hpp"
#include "flexiv_hardware/joint_motion_limits.hpp"
#include "flexiv_hardware/recovery_node.hpp"
#include "flexiv_hardware/robot_system_control.hpp"

namespace flexiv_hardware {

enum StoppingInterface
{
    NONE,
    STOP_POSITION,
    STOP_VELOCITY,
    STOP_EFFORT
};

class FlexivHardwareInterface : public hardware_interface::SystemInterface
{
public:
    RCLCPP_SHARED_PTR_DEFINITIONS(FlexivHardwareInterface)

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo& info) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State& previous_state) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::CallbackReturn on_shutdown(
        const rclcpp_lifecycle::State& previous_state) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State& previous_state) override;

    FLEXIV_HARDWARE_PUBLIC
    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    FLEXIV_HARDWARE_PUBLIC
    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::return_type prepare_command_mode_switch(
        const std::vector<std::string>& start_interfaces,
        const std::vector<std::string>& stop_interfaces) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::return_type perform_command_mode_switch(
        const std::vector<std::string>& start_interfaces,
        const std::vector<std::string>& stop_interfaces) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::return_type read(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

    FLEXIV_HARDWARE_PUBLIC
    hardware_interface::return_type write(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
    /**
     * @brief [Blocking] Wait for the robot to become operational, up to [timeout]. Logs the
     * operational status while waiting so a stuck robot explains itself.
     * @return True if the robot became operational, false on timeout.
     */
    bool WaitUntilOperational(std::chrono::seconds timeout);

    /**
     * @brief Log each switch between normal and reduced state. Since RDK v1.10 the robot stays
     * operational in reduced state and keeps following the commands, so the operator has to slow
     * them down to within the reduced safety limits.
     */
    void ReportReducedState();

    /**
     * @brief Set the joint command buffers to hold the currently measured position, so that
     * resuming control cannot apply a stale command.
     */
    void SynchronizeCommandsWithState();

    /**
     * @brief Advance the velocity control targets by the commanded velocities over one cycle,
     * keeping each within kMaxVelocityTargetLead of the measured position.
     */
    void AdvanceVelocityTargets(double dt);

    /**
     * @brief Notice a robot that was moved while the driver was not ready, and warn about it once
     * on the return to READY. Called from read().
     */
    void TrackPositionChangeAcrossInterruption();

    /**
     * @brief [Blocking] Stop the robot, but only if it is operational. Stop() switches the control
     * mode internally, which the robot rejects unless it is operational -- and a robot that is not
     * operational is not executing anything, so there is nothing to stop.
     */
    void StopIfOperational();

    /**
     * @brief [Blocking] Zero the force/torque sensor with the ZeroFTSensor primitive, then return
     * the robot to IDLE. Called before entering the Cartesian motion-force mode.
     * @return False if the robot is not ready, faulted or the primitive did not finish in time.
     */
    bool ZeroForceTorqueSensor();

    /**
     * @brief Send the motion command of the running controller, if any. Throws whatever the RDK
     * throws, which write() handles.
     * @return True if a real-time command was streamed.
     */
    bool SendMotionCommands(double dt);

    /** @brief Tear down the recovery node and release the robot connection. */
    void Disconnect();

    // Flexiv RDK
    std::unique_ptr<flexiv::rdk::Robot> robot_;

    // Recovery interface, hosted on an executor owned here
    std::unique_ptr<RobotSystemControl> robot_system_control_;
    std::shared_ptr<DriverStatus> driver_status_;
    std::shared_ptr<RecoveryNode> recovery_node_;
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread executor_thread_;

    // Joint impedance interface, hosted on the same executor
    std::shared_ptr<JointImpedanceConfigNode> joint_impedance_config_node_;

    // Cartesian motion-force interface, hosted on the same executor
    std::shared_ptr<CartesianMotionForceConfigNode> cartesian_config_node_;

    // RDK control modes for the joint position and velocity interfaces and for the Cartesian
    // interfaces, real-time (streamed every cycle) or non-real-time
    flexiv::rdk::Mode rdk_control_mode_;
    flexiv::rdk::Mode rdk_cartesian_mode_;
    bool rdk_realtime_ = false;
    // Withhold motion once real-time commands arrive late too often, or only warn as the RDK does
    bool withhold_on_timeliness_failure_ = true;

    // Joint commands
    std::vector<double> hw_commands_joint_positions_;
    std::vector<double> hw_commands_joint_velocities_;
    // Position targets for velocity control, advanced by the commanded velocity every cycle
    std::vector<double> velocity_targets_;
    std::vector<double> hw_commands_joint_efforts_;

    // Limits passed with every non-real-time joint position command, in RDK order
    std::vector<double> max_joint_vel_;
    std::vector<double> max_joint_acc_;

    // Robot DoF and per-cycle target buffers in RDK order, sized on configure so that write()
    // neither copies RobotInfo nor allocates
    size_t rdk_dof_ = 0;
    std::vector<double> target_pos_;
    std::vector<double> target_vel_;
    std::vector<double> target_acc_;
    std::vector<double> target_torque_;

    // Last targets streamed in a real-time mode, held while the commands are not finite, since a
    // real-time mode must receive a command every cycle
    std::vector<double> last_joint_target_;
    std::array<double, flexiv::rdk::kPoseSize> last_cartesian_target_;

    // Whether the timeliness failure flag has been seen clear since the last controller start. The
    // RDK flag does not decay while nothing is streamed, so a restart begins with it still raised.
    bool timeliness_clear_since_sync_ = false;
    // Whether entering reduced state has been reported, so that each switch is logged once
    bool reduced_reported_ = false;
    // Set while prepare_command_mode_switch() zeros the F/T sensor for a Cartesian controller start
    // and until the switch is performed. Zeroing takes the robot out of the mode of the controller
    // being stopped, which write() would otherwise report as the robot dropping out of it.
    std::atomic<bool> zeroing_ft_sensor_ {false};

    // Joint states
    std::vector<double> hw_states_joint_positions_;
    std::vector<double> hw_states_joint_velocities_;
    std::vector<double> hw_states_joint_efforts_;

    // Cartesian commands and states, in RDK order
    std::array<double, flexiv::rdk::kPoseSize> hw_commands_cartesian_pose_;
    std::array<double, flexiv::rdk::kCartDoF> hw_commands_cartesian_wrench_;
    std::array<double, flexiv::rdk::kCartDoF> hw_commands_cartesian_velocity_;
    std::array<double, flexiv::rdk::kPoseSize> hw_states_cartesian_pose_;

    // Limits passed with every Cartesian command, written by the Cartesian config node
    std::atomic<double> cartesian_max_linear_vel_ {CartesianMotionLimits {}.max_linear_vel};
    std::atomic<double> cartesian_max_angular_vel_ {CartesianMotionLimits {}.max_angular_vel};
    std::atomic<double> cartesian_max_linear_acc_ {CartesianMotionLimits {}.max_linear_acc};
    std::atomic<double> cartesian_max_angular_acc_ {CartesianMotionLimits {}.max_angular_acc};

    // Full names of the Cartesian command interfaces, for matching controller claims
    std::vector<std::string> cartesian_command_interface_names_;

    // Robot States
    flexiv::rdk::RobotStates hw_flexiv_robot_states_;
    flexiv::rdk::RobotStates* hw_flexiv_robot_states_addr_ = &hw_flexiv_robot_states_;

    // GPIO commands and states
    std::vector<double> hw_commands_gpio_out_;

    // Joint positions as last measured before the driver left READY, for detecting a robot that
    // was moved while it was not being commanded. Empty while the driver is ready.
    std::vector<double> positions_before_interruption_;
    bool was_ready_ = false;

    std::vector<double> hw_states_gpio_in_;

    // Map from RDK joint index to ROS joint index
    // RDK expects: [ext_axis_1, ..., ext_axis_N, arm_joint_1, ..., arm_joint_7]
    std::vector<size_t> rdk_to_ros_map_;

    // Current digital output map
    std::map<unsigned int, bool> current_digital_outputs_;

    static rclcpp::Logger getLogger();

    // Control modes
    std::vector<uint> stop_modes_;
    std::vector<std::string> start_modes_;
    bool position_controller_running_;
    bool velocity_controller_running_;
    bool torque_controller_running_;
    bool cartesian_controller_running_ = false;
    bool cartesian_start_requested_ = false;
    bool cartesian_stop_requested_ = false;
};

} /* namespace flexiv_hardware */
#endif /* FLEXIV_HARDWARE__FLEXIV_HARDWARE_INTERFACE_HPP_ */
