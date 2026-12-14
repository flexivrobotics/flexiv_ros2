/**
 * @file gripper_action_server.hpp
 * @brief Header file for GripperActionServer class
 * @copyright Copyright (C) 2016-2024 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_GRIPPER__GRIPPER_ACTION_SERVER_HPP_
#define FLEXIV_GRIPPER__GRIPPER_ACTION_SERVER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// ROS
#include "control_msgs/action/gripper_command.hpp"
#include "flexiv_msgs/action/grasp.hpp"
#include "flexiv_msgs/action/move.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/trigger.hpp"

// Flexiv
#include "flexiv/rdk/data.hpp"
#include "flexiv/rdk/gripper.hpp"
#include "flexiv/rdk/robot.hpp"
#include "flexiv/rdk/tool.hpp"

#include "flexiv_hardware/fault_recovery.hpp"

namespace flexiv_gripper {

class GripperActionServer : public rclcpp::Node
{

public:
    using Grasp = flexiv_msgs::action::Grasp;
    using GoalHandleGrasp = rclcpp_action::ServerGoalHandle<Grasp>;

    using Move = flexiv_msgs::action::Move;
    using GoalHandleMove = rclcpp_action::ServerGoalHandle<Move>;

    using GripperCommand = control_msgs::action::GripperCommand;
    using GoalHandleGripperCommand = rclcpp_action::ServerGoalHandle<GripperCommand>;

    using Trigger = std_srvs::srv::Trigger;

    explicit GripperActionServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    ~GripperActionServer() override;

private:
    // gripper actions
    enum class GripperAction
    {
        kGrasp,
        kMove,
        kGripperCommand
    };

    // How a gripper action ended, as observed from the gripper states
    enum class Completion
    {
        kReachedGoal, // stopped at the target width, or a grasp settled
        kStalled,     // stopped before reaching the target width
        kNoMotion,    // a grasp moved nothing
        kTimedOut,
        kCanceled,
        kPreempted, // superseded by a newer goal or a stop request
        kShutdown
    };

    // return string of the gripper action
    static std::string GetGripperActionName(GripperAction action);

    // Flexiv RDK
    std::unique_ptr<flexiv::rdk::Robot> robot_;
    std::unique_ptr<flexiv::rdk::Gripper> gripper_;
    std::unique_ptr<flexiv::rdk::Tool> tool_;

    // Joint group whose gripper this node controls.
    // Only single-arm groups (ARM_1, ARM_2) are valid for grippers.
    // A dual-arm robot runs two instances of this node, one per arm group.
    flexiv::rdk::JointGroup joint_group_;

    rclcpp_action::Server<Grasp>::SharedPtr grasp_action_server_;
    rclcpp_action::Server<Move>::SharedPtr move_action_server_;
    rclcpp_action::Server<GripperCommand>::SharedPtr gripper_command_action_server_;
    rclcpp::Service<Trigger>::SharedPtr stop_service_;
    rclcpp::TimerBase::SharedPtr state_publish_timer_;

    // Limits of the enabled gripper, read once after Enable()
    flexiv::rdk::GripperParams gripper_params_;

    std::mutex gripper_states_mutex_;
    flexiv::rdk::GripperStates current_gripper_states_;

    double default_velocity_;
    double default_max_force_;

    /**
     * @brief Clamp a commanded velocity or force magnitude into the gripper's range, keeping its
     * sign, and warn when it changes. The defaults suit one gripper and may not suit another.
     */
    double ClampToGripperRange(double value, double min, double max, const char* what) const;
    double width_tolerance_;
    std::chrono::nanoseconds action_timeout_ {0};
    std::chrono::nanoseconds feedback_period_ {0};

    // Incremented by every accepted goal and stop request, so that older goals stop waiting.
    // Changed only while holding goal_mutex_, so that goal_cv_ waiters see every change.
    std::atomic<std::uint64_t> active_goal_id_ {0};

    // An accepted goal waiting for the worker thread
    struct GoalJob
    {
        std::uint64_t goal_id = 0;
        std::function<void()> execute; // send the command and report the result
        std::function<void()> preempt; // abort the goal without sending its command
    };

    // One worker thread runs the goals in the order they were accepted. Only the newest goal
    // waits: a newer one replaces it, and also preempts the goal being run.
    std::mutex goal_mutex_;
    std::condition_variable goal_cv_;
    std::optional<GoalJob> pending_goal_;
    std::atomic<bool> shutting_down_ {false};
    std::thread goal_worker_;

    // Gripper joint states publisher
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr gripper_ready_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gripper_joint_states_publisher_;
    std::vector<std::string> gripper_joint_names_;

    /**
     * @brief Publish the current gripper states.
     */
    void PublishGripperStates();

    /**
     * @brief Read the states of this node's gripper.
     * @param[out] states Set to the gripper states if they could be read, left unchanged otherwise.
     * @return False if the RDK could not report them, which is logged.
     */
    bool ReadGripperStates(flexiv::rdk::GripperStates& states);

    /**
     * @brief Stop the gripper.
     * @param[out] response Success or failure of the service call.
     */
    void StopServiceCallback(const std::shared_ptr<Trigger::Response>& response);

    /**
     * @brief Handle the gripper action cancel request.
     * @param[in] action Gripper action to cancel.
     */
    rclcpp_action::CancelResponse HandleCancel(GripperAction action);

    /**
     * @brief Handle the gripper action goal request.
     * @param[in] action Gripper action to handle.
     */
    rclcpp_action::GoalResponse HandleGoal(GripperAction action);

    /**
     * @brief Perform the gripper move action.
     */
    void ExecuteMove(const std::shared_ptr<GoalHandleMove>& goal_handle, std::uint64_t goal_id);

    /**
     * @brief Perform the gripper grasp action.
     */
    void ExecuteGrasp(const std::shared_ptr<GoalHandleGrasp>& goal_handle, std::uint64_t goal_id);

    /**
     * @brief Perform the gripper command action.
     * @param[in] goal_handle The goal handle of the action.
     */
    void ExecuteGripperCommand(
        const std::shared_ptr<GoalHandleGripperCommand>& goal_handle, std::uint64_t goal_id);

    /**
     * @brief Send a Move or Grasp command, wait for it to complete and report the result.
     * @tparam T Gripper action message type (Grasp or Move).
     * @param[in] goal_handle The goal handle of the action.
     * @param[in] goal_id ID given to the goal when it was accepted, see active_goal_id_.
     * @param[in] action The gripper action to execute.
     * @param[in] command The RDK function to execute the gripper command.
     * @param[in] target_width Target width for position commands, empty for a grasp.
     * @param[in] velocity Finger velocity used to estimate the motion duration [m/s].
     */
    template <typename T>
    void ExecuteCommand(const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle,
        std::uint64_t goal_id, GripperAction action, const std::function<void()>& command,
        std::optional<double> target_width, double velocity);

    /**
     * @brief Queue an accepted goal for the worker thread, replacing a goal that has not started.
     * @param[in] goal_handle The goal handle of the action.
     * @param[in] execute Runs the goal, given the ID it was accepted with.
     */
    template <typename T>
    void AcceptGoal(const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle,
        const std::function<void(std::uint64_t)>& execute);

    /**
     * @brief Abort a goal, without throwing if its result can no longer be published.
     * @param[in] goal_handle The goal handle of the action.
     * @param[in] result The result to report.
     */
    template <typename T>
    void AbortGoal(const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle,
        const std::shared_ptr<typename T::Result>& result);

    /**
     * @brief Abort a goal that was superseded before it started.
     */
    template <typename T>
    void AbortPreempted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle);

    /**
     * @brief Run the accepted goals one at a time, until the node is destroyed.
     */
    void GoalWorkerLoop();

    /**
     * @brief Wait one feedback period, returning early if the goal is preempted or the node is
     * destroyed.
     * @param[in] goal_id ID of the goal waiting, see active_goal_id_.
     */
    void SleepUnlessPreempted(std::uint64_t goal_id);

    /**
     * @brief Poll the gripper states until the command just sent has finished.
     * @param[in] goal_id ID of the goal waiting, see active_goal_id_.
     * @param[in] target_width Target width for position commands, empty for a grasp.
     * @param[in] velocity Finger velocity used to estimate the motion duration [m/s].
     * @param[in] is_canceling Returns true when the goal is being canceled.
     * @param[in] publish_feedback Called with the latest gripper states at the feedback rate.
     * @param[out] final_states Gripper states when the wait ended.
     * @return How the command ended.
     */
    Completion WaitForCompletion(std::uint64_t goal_id, std::optional<double> target_width,
        double velocity, const std::function<bool()>& is_canceling,
        const std::function<void(const flexiv::rdk::GripperStates&)>& publish_feedback,
        flexiv::rdk::GripperStates& final_states);
};

} // namespace flexiv_gripper

#endif /* FLEXIV_GRIPPER__GRIPPER_ACTION_SERVER_HPP_ */
