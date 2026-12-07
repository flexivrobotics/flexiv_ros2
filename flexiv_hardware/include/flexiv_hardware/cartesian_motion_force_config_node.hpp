/**
 * @file cartesian_motion_force_config_node.hpp
 * @brief ROS node hosted by the hardware interface, exposing the settings of the robot's unified
 * Cartesian motion-force controller used in the Cartesian motion-force control mode.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#ifndef FLEXIV_HARDWARE__CARTESIAN_MOTION_FORCE_CONFIG_NODE_HPP_
#define FLEXIV_HARDWARE__CARTESIAN_MOTION_FORCE_CONFIG_NODE_HPP_

#include <array>
#include <functional>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

#include "flexiv/rdk/data.hpp"

#include "flexiv_msgs/srv/set_cartesian_impedance.hpp"
#include "flexiv_msgs/srv/set_cartesian_motion_limits.hpp"
#include "flexiv_msgs/srv/set_force_control_axis.hpp"
#include "flexiv_msgs/srv/set_force_control_frame.hpp"
#include "flexiv_msgs/srv/set_max_contact_wrench.hpp"
#include "flexiv_msgs/srv/set_null_space_objectives.hpp"
#include "flexiv_msgs/srv/set_null_space_posture.hpp"
#include "flexiv_msgs/srv/set_passive_force_control.hpp"

#include "flexiv_hardware/fault_recovery.hpp"

namespace flexiv_hardware {

//======================================= INTERFACE NAMES ==========================================

/** Interfaces of the "<prefix>tcp" component, in RDK order: [x, y, z, qw, qx, qy, qz]. */
constexpr std::array<const char*, flexiv::rdk::kPoseSize> kCartesianPoseInterfaces
    = {"cartesian_pose_x", "cartesian_pose_y", "cartesian_pose_z", "cartesian_pose_qw",
        "cartesian_pose_qx", "cartesian_pose_qy", "cartesian_pose_qz"};
constexpr std::array<const char*, flexiv::rdk::kCartDoF> kCartesianWrenchInterfaces
    = {"cartesian_wrench_fx", "cartesian_wrench_fy", "cartesian_wrench_fz", "cartesian_wrench_mx",
        "cartesian_wrench_my", "cartesian_wrench_mz"};
constexpr std::array<const char*, flexiv::rdk::kCartDoF> kCartesianVelocityInterfaces
    = {"cartesian_velocity_vx", "cartesian_velocity_vy", "cartesian_velocity_vz",
        "cartesian_velocity_wx", "cartesian_velocity_wy", "cartesian_velocity_wz"};

/**
 * @brief [Non-blocking] Full names of the Cartesian command interfaces of one arm, pose first,
 * then wrench, then velocity.
 * @param[in] prefix Joint prefix of the arm, e.g. "Enlight-L-123456_" or "left_Enlight-LL-123456_".
 */
std::vector<std::string> CartesianCommandInterfaceNames(const std::string& prefix);

//==================================== SETTING VALUE TYPES ========================================

using CartesianArray = std::array<double, flexiv::rdk::kCartDoF>;
using CartesianFlags = std::array<bool, flexiv::rdk::kCartDoF>;
using LinearArray = std::array<double, flexiv::rdk::kCartDoF / 2>;
using PoseArray = std::array<double, flexiv::rdk::kPoseSize>;

/** Damping ratio the robot uses when SetCartesianImpedance() is given no Z_x. */
constexpr double kNominalCartesianDampingRatio = 0.7;

/** Arguments of SetNullSpaceObjectives() for one arm, defaulting to the RDK defaults. */
struct NullSpaceObjectives
{
    double linear_manipulability = 0.0;
    double angular_manipulability = 0.0;
    double ref_positions_tracking = 0.5;
};

/** Limits passed with every non-real-time Cartesian command of one arm, defaulting to the RDK's. */
struct CartesianMotionLimits
{
    double max_linear_vel = 0.5;  // [m/s]
    double max_angular_vel = 1.0; // [rad/s]
    double max_linear_acc = 2.0;  // [m/s^2]
    double max_angular_acc = 5.0; // [rad/s^2]
};

/**
 * @brief The calls the node makes, supplied by the hardware interface. Every vector holds one entry
 * per arm (single-arm joint group), except the null-space posture, which is ROS-ordered over all
 * arm joints. All but
 * set_motion_limits are blocking RDK setters and throw as the RDK does.
 */
struct CartesianMotionForceSetters
{
    std::function<void(
        const std::vector<CartesianArray>& k_x, const std::vector<CartesianArray>& z_x)>
        set_cartesian_impedance;
    std::function<void(const std::vector<CartesianArray>& max_wrench)> set_max_contact_wrench;
    std::function<void(const std::vector<double>& ref_positions)> set_null_space_posture;
    std::function<void(const std::vector<NullSpaceObjectives>& objectives)>
        set_null_space_objectives;
    std::function<void(const std::vector<CartesianFlags>& enabled_axes,
        const std::vector<LinearArray>& max_linear_vel)>
        set_force_control_axis;
    std::function<void(const std::vector<flexiv::rdk::CoordType>& root_coord,
        const std::vector<PoseArray>& t_in_root)>
        set_force_control_frame;
    std::function<void(const std::vector<bool>& enabled)> set_passive_force_control;
    /** Non-blocking: stores the limits the control loop passes with ExecuteNrtCmd(). */
    std::function<void(const std::vector<CartesianMotionLimits>& limits)> set_motion_limits;
    /**
     * Non-blocking: per arm, whether a maximum contact moment is in effect, i.e. was set to a
     * finite value since the robot last entered the Cartesian mode. Empty if none is.
     */
    std::function<std::vector<bool>()> max_contact_moment_set;
};

/** @brief Bounds the RDK validates against. */
struct CartesianMotionForceBounds
{
    std::vector<CartesianArray> k_x_nom; // One per arm [N/m]:[Nm/rad]
    std::vector<double> q_min;           // ROS arm joint order [rad]
    std::vector<double> q_max;           // ROS arm joint order [rad]
    /** Moment control needs a 6-axis F/T sensor at the flange, which the RDK cannot report. */
    bool moment_control_needs_flange_ft_sensor = false;
};

/**
 * @brief [Non-blocking] Check the conditions of moment control, i.e. force control of any of the
 * rotational axes Rx, Ry and Rz, for one arm. The robot only checks them once it applies the
 * setting, and faults if any is not met (RDK v2.2).
 * @param[in] enabled_axes The axes to enable for force control, [X, Y, Z, Rx, Ry, Rz].
 * @param[in] max_contact_moment_set Whether a maximum contact moment is in effect for the arm.
 * @return Empty if no rotational axis is enabled, or if the conditions are met; otherwise which
 * one is not. The F/T sensor condition is not checked here, see
 * CartesianMotionForceBounds::moment_control_needs_flange_ft_sensor.
 */
std::string CheckMomentControl(const CartesianFlags& enabled_axes, bool max_contact_moment_set);

//========================================== THE NODE ==============================================

/**
 * @brief Node that configures the robot's unified Cartesian motion-force controller, hosted on the
 * controller manager's executor. As in the RDK, the settings are only accepted while the robot is
 * in the Cartesian motion-force mode. Nothing is held or re-applied, so every controller start
 * begins from the robot's defaults, which the robot restores on every mode entry.
 */
class CartesianMotionForceConfigNode : public rclcpp::Node
{
public:
    using SetCartesianImpedance = flexiv_msgs::srv::SetCartesianImpedance;
    using SetCartesianMotionLimits = flexiv_msgs::srv::SetCartesianMotionLimits;
    using SetForceControlAxis = flexiv_msgs::srv::SetForceControlAxis;
    using SetForceControlFrame = flexiv_msgs::srv::SetForceControlFrame;
    using SetMaxContactWrench = flexiv_msgs::srv::SetMaxContactWrench;
    using SetNullSpaceObjectives = flexiv_msgs::srv::SetNullSpaceObjectives;
    using SetNullSpacePosture = flexiv_msgs::srv::SetNullSpacePosture;
    using SetPassiveForceControl = flexiv_msgs::srv::SetPassiveForceControl;

    /**
     * @param[in] robot_sn Serial number of the robot, used as the node namespace.
     * @param[in] joint_names ROS arm joint names in URDF order, indexing the null-space posture.
     * @param[in] bounds Bounds, with one k_x_nom per arm. Its size sets the number of arms.
     * @param[in] status Status shared with the real-time control loop. Must outlive this node.
     * @param[in] setters The calls to make. Must stay valid for the lifetime of this node.
     */
    CartesianMotionForceConfigNode(const std::string& robot_sn,
        std::vector<std::string> joint_names, CartesianMotionForceBounds bounds,
        std::shared_ptr<DriverStatus> status, CartesianMotionForceSetters setters);

    ~CartesianMotionForceConfigNode() override;

private:
    size_t num_robots() const { return bounds_.k_x_nom.size(); }

    /**
     * @brief Check the preconditions shared by all services.
     * @return False if the request must be refused, with [message] explaining why.
     */
    bool CheckPreconditions(std::string& message) const;

    /**
     * @brief Shared flow of all services: refuse on [error] or a failed precondition, otherwise
     * deliver.
     * @param[in] error Validation error, empty if the request is valid.
     * @param[in] deliver Makes the call.
     */
    void Serve(const std::string& property, const std::string& error,
        const std::function<void()>& deliver, bool& success, std::string& message);

    void HandleSetCartesianImpedance(const std::shared_ptr<SetCartesianImpedance::Request> request,
        std::shared_ptr<SetCartesianImpedance::Response> response);
    void HandleSetCartesianMotionLimits(
        const std::shared_ptr<SetCartesianMotionLimits::Request> request,
        std::shared_ptr<SetCartesianMotionLimits::Response> response);
    void HandleSetForceControlAxis(const std::shared_ptr<SetForceControlAxis::Request> request,
        std::shared_ptr<SetForceControlAxis::Response> response);
    void HandleSetForceControlFrame(const std::shared_ptr<SetForceControlFrame::Request> request,
        std::shared_ptr<SetForceControlFrame::Response> response);
    void HandleSetMaxContactWrench(const std::shared_ptr<SetMaxContactWrench::Request> request,
        std::shared_ptr<SetMaxContactWrench::Response> response);
    void HandleSetNullSpaceObjectives(
        const std::shared_ptr<SetNullSpaceObjectives::Request> request,
        std::shared_ptr<SetNullSpaceObjectives::Response> response);
    void HandleSetNullSpacePosture(const std::shared_ptr<SetNullSpacePosture::Request> request,
        std::shared_ptr<SetNullSpacePosture::Response> response);
    void HandleSetPassiveForceControl(
        const std::shared_ptr<SetPassiveForceControl::Request> request,
        std::shared_ptr<SetPassiveForceControl::Response> response);

    const std::vector<std::string> joint_names_;
    const CartesianMotionForceBounds bounds_;
    std::shared_ptr<DriverStatus> status_;
    CartesianMotionForceSetters setters_;

    rclcpp::Service<SetCartesianImpedance>::SharedPtr set_cartesian_impedance_service_;
    rclcpp::Service<SetCartesianMotionLimits>::SharedPtr set_cartesian_motion_limits_service_;
    rclcpp::Service<SetForceControlAxis>::SharedPtr set_force_control_axis_service_;
    rclcpp::Service<SetForceControlFrame>::SharedPtr set_force_control_frame_service_;
    rclcpp::Service<SetMaxContactWrench>::SharedPtr set_max_contact_wrench_service_;
    rclcpp::Service<SetNullSpaceObjectives>::SharedPtr set_null_space_objectives_service_;
    rclcpp::Service<SetNullSpacePosture>::SharedPtr set_null_space_posture_service_;
    rclcpp::Service<SetPassiveForceControl>::SharedPtr set_passive_force_control_service_;

    /** Shared by all services, so two blocking RDK calls are never in flight at once. */
    rclcpp::CallbackGroup::SharedPtr service_callback_group_;
};

} /* namespace flexiv_hardware */

#endif /* FLEXIV_HARDWARE__CARTESIAN_MOTION_FORCE_CONFIG_NODE_HPP_ */
