#include <algorithm>
#include <cmath>
#include <thread>

#include "rclcpp_components/register_node_macro.hpp"

#include "flexiv_gripper/gripper_action_server.hpp"

namespace {

constexpr int kDefaultStatePublishRate = 30;     // [Hz]
constexpr int kDefaultFeedbackPublishRate = 10;  // [Hz]
constexpr double kDefaultVelocity = 0.1;         // [m/s]
constexpr double kDefaultMaxForce = 20;          // [N]
constexpr double kDefaultWidthTolerance = 0.002; // [m]
constexpr double kDefaultActionTimeout = 10.0;   // [s]
constexpr char kDefaultGripperJointName[] = "finger_width_joint";

// Bounded wait for the robot to become operational when using a normal RDK instance.
constexpr std::chrono::seconds kOperationalTimeout {30};

// Time the fingers must stay still before a command is considered finished, which also gives a
// freshly delivered command time to show up as motion in the gripper states.
constexpr std::chrono::milliseconds kSettleTime {500};

std::chrono::nanoseconds ToNanoseconds(double seconds)
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(seconds));
}

/**
 * @brief Resolve the joint group whose gripper this node controls.
 * @param[in] group_name Requested group name ("ARM_1", "ARM_2", ...). Empty means auto-detect.
 * @param[in] single_arm_groups Single-arm groups reported by the connected robot.
 * @return Resolved joint group.
 * @throw std::invalid_argument if the name is unknown, or if auto-detect is ambiguous (more than
 * one single-arm group) or finds no group.
 */
flexiv::rdk::JointGroup ResolveJointGroup(const std::string& group_name,
    const std::map<flexiv::rdk::JointGroup, std::string>& single_arm_groups)
{
    if (group_name.empty()) {
        if (single_arm_groups.size() == 1) {
            return single_arm_groups.begin()->first;
        }
        throw std::invalid_argument(
            "Parameter 'joint_group' must be specified (e.g. ARM_1 or ARM_2) because the connected "
            "robot reports multiple single-arm groups");
    }
    for (const auto& [group, name] : flexiv::rdk::JointGroupNames()) {
        if (name == group_name) {
            if (single_arm_groups.count(group) == 0) {
                throw std::invalid_argument("Joint group '" + group_name
                    + "' is not a single-arm group of the connected robot; a gripper can only be "
                      "controlled on a single-arm group (e.g. ARM_1 or ARM_2)");
            }
            return group;
        }
    }
    throw std::invalid_argument("Unknown joint_group '" + group_name + "'");
}

} // namespace

namespace flexiv_gripper {

GripperActionServer::GripperActionServer(const rclcpp::NodeOptions& options)
: Node("flexiv_gripper_node", options)
{
    this->declare_parameter("robot_sn", std::string());
    this->declare_parameter("device_name", std::string());
    this->declare_parameter("gripper_name", std::string()); // deprecated alias of device_name
    this->declare_parameter("tool_name", std::string());
    this->declare_parameter("state_publish_rate", kDefaultStatePublishRate);
    this->declare_parameter("feedback_publish_rate", kDefaultFeedbackPublishRate);
    this->declare_parameter("default_velocity", kDefaultVelocity);
    this->declare_parameter("default_max_force", kDefaultMaxForce);
    this->declare_parameter("width_tolerance", kDefaultWidthTolerance);
    this->declare_parameter("action_timeout", kDefaultActionTimeout);
    this->declare_parameter("gripper_joint_names", std::vector<std::string>());
    this->declare_parameter("joint_group", std::string());

    const std::string robot_sn = this->get_parameter("robot_sn").as_string();
    if (robot_sn.empty()) {
        RCLCPP_FATAL(this->get_logger(), "Parameter 'robot_sn' is not set");
        throw std::invalid_argument("Parameter 'robot_sn' is not set");
    }

    std::string device_name = this->get_parameter("device_name").as_string();
    const std::string deprecated_gripper_name = this->get_parameter("gripper_name").as_string();
    if (!deprecated_gripper_name.empty()) {
        RCLCPP_WARN(this->get_logger(),
            "Parameter 'gripper_name' is deprecated, use 'device_name' instead. Using '%s'",
            deprecated_gripper_name.c_str());
        device_name = deprecated_gripper_name;
    }
    if (device_name.empty()) {
        RCLCPP_FATAL(this->get_logger(), "Parameter 'device_name' is not set");
        throw std::invalid_argument("Parameter 'device_name' is not set");
    }

    // The tool is usually named after the gripper, but Flexiv Elements lists tools and devices
    // separately
    std::string tool_name = this->get_parameter("tool_name").as_string();
    if (tool_name.empty()) {
        tool_name = device_name;
    }

    this->default_velocity_ = this->get_parameter("default_velocity").as_double();
    this->default_max_force_ = this->get_parameter("default_max_force").as_double();
    this->width_tolerance_ = this->get_parameter("width_tolerance").as_double();
    const double action_timeout = this->get_parameter("action_timeout").as_double();
    if (width_tolerance_ <= 0.0 || action_timeout <= 0.0) {
        RCLCPP_FATAL(this->get_logger(),
            "Parameters 'width_tolerance' and 'action_timeout' must be positive");
        throw std::invalid_argument(
            "Parameters 'width_tolerance' and 'action_timeout' must be positive");
    }
    this->action_timeout_ = ToNanoseconds(action_timeout);

    this->gripper_joint_names_ = this->get_parameter("gripper_joint_names").as_string_array();
    if (this->gripper_joint_names_.empty() || this->gripper_joint_names_[0].empty()) {
        RCLCPP_WARN(this->get_logger(), "Parameter 'gripper_joint_names' is not set, using '%s'",
            kDefaultGripperJointName);
        this->gripper_joint_names_ = {kDefaultGripperJointName};
    }

    const double kStatePublishRate
        = static_cast<double>(this->get_parameter("state_publish_rate").as_int());
    const double kFeedbackPublishRate
        = static_cast<double>(this->get_parameter("feedback_publish_rate").as_int());
    this->feedback_period_ = rclcpp::WallRate(kFeedbackPublishRate).period();
    this->gripper_ready_publisher_ = this->create_publisher<std_msgs::msg::Bool>(
        "~/ready", rclcpp::QoS(1).reliable().transient_local());

    try {
        RCLCPP_INFO(this->get_logger(), "Connecting to robot %s ...", robot_sn.c_str());
        robot_ = std::make_unique<flexiv::rdk::Robot>(robot_sn, true);

        RCLCPP_INFO(this->get_logger(), "Successfully connected to robot");

        // Bring the robot up if needed. Nothing to do when the robot driver already has.
        if (robot_->fault()) {
            RCLCPP_WARN(this->get_logger(), "Fault occurred on robot server, trying to clear ...");
            if (!robot_->ClearFault()) {
                RCLCPP_FATAL(get_logger(), "Fault cannot be cleared, exiting ...");
                throw std::runtime_error("Fault cannot be cleared");
            }
            RCLCPP_INFO(this->get_logger(), "Fault on robot server is cleared");
        }

        if (!robot_->operational()) {
            // ServoOn() throws if the E-stop is not released, so report the real cause first.
            if (!robot_->estop_released()) {
                throw std::runtime_error(flexiv_hardware::DescribeStartupCondition(
                    {robot_->connected(), robot_->operational_status(), false}));
            }

            RCLCPP_INFO(this->get_logger(), "Servoing on robot ...");
            robot_->ServoOn();

            // Bounded, so that a robot that never becomes ready fails the node startup with
            // an actionable message instead of hanging in the constructor forever.
            const auto deadline = std::chrono::steady_clock::now() + kOperationalTimeout;
            while (!robot_->operational()) {
                if (std::chrono::steady_clock::now() >= deadline) {
                    throw std::runtime_error(
                        "Robot did not become operational within "
                        + std::to_string(kOperationalTimeout.count()) + " s. "
                        + flexiv_hardware::DescribeRobotCondition(
                            {robot_->connected(), robot_->operational_status(), false}));
                }
                RCLCPP_INFO(this->get_logger(), "Waiting for the robot to become operational: %s",
                    flexiv_hardware::OperationalStatusName(robot_->operational_status()).c_str());
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            RCLCPP_INFO(this->get_logger(), "Robot is now operational");
        }

        const std::string joint_group_name = this->get_parameter("joint_group").as_string();
        this->joint_group_ = ResolveJointGroup(joint_group_name, robot_->info().single_arm_groups);
        RCLCPP_INFO(this->get_logger(), "Controlling gripper for joint group [%s]",
            flexiv::rdk::JointGroupNames().at(joint_group_).c_str());

        RCLCPP_INFO(this->get_logger(), "Initializing Flexiv gripper control interface");
        this->gripper_ = std::make_unique<flexiv::rdk::Gripper>(*robot_);
        this->tool_ = std::make_unique<flexiv::rdk::Tool>(*robot_);

        // Enable the specified gripper as a device for this joint group
        RCLCPP_INFO(this->get_logger(), "Enabling gripper %s ...", device_name.c_str());
        gripper_->Enable(joint_group_, device_name);
        gripper_params_ = gripper_->params().at(joint_group_);
        RCLCPP_INFO(this->get_logger(),
            "Gripper limits: width [%.3f, %.3f] m, velocity [%.3f, %.3f] m/s, force [%.1f, %.1f] N",
            gripper_params_.min_width, gripper_params_.max_width, gripper_params_.min_vel,
            gripper_params_.max_vel, gripper_params_.min_force, gripper_params_.max_force);

        // Switch robot tool to gripper so the gravity compensation and TCP location is updated
        RCLCPP_INFO(this->get_logger(), "Switching robot tool to %s ...", tool_name.c_str());
        tool_->Switch(joint_group_, tool_name);

        // Manually initialize the gripper, not all grippers need this step
        RCLCPP_INFO(
            this->get_logger(), "Initializing gripper, this process takes about 10 seconds ..");
        gripper_->Init(joint_group_);
        std::this_thread::sleep_for(std::chrono::seconds(10));
        RCLCPP_INFO(this->get_logger(), "Gripper initialization completed");

        // Get the current gripper states, which the RDK may not report yet right after Init().
        // The status timer keeps reading them, so the node carries on if they are late.
        const auto states_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!ReadGripperStates(this->current_gripper_states_)
               && std::chrono::steady_clock::now() < states_deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } catch (const std::exception& e) {
        RCLCPP_FATAL(this->get_logger(), "%s", e.what());
        throw;
    }

    // Create the stop service server
    this->stop_service_
        = create_service<Trigger>("~/stop", [this](std::shared_ptr<Trigger::Request> /*request*/,
                                                std::shared_ptr<Trigger::Response> response) {
              return StopServiceCallback(std::move(response));
          });

    // Create the action servers
    const auto kMoveAction = GripperAction::kMove;
    this->move_action_server_ = rclcpp_action::create_server<Move>(
        this, "~/move",
        [this, kMoveAction](auto /*uuid*/, auto /*goal*/) { return HandleGoal(kMoveAction); },
        [this, kMoveAction](const auto& /*goal_handle*/) { return HandleCancel(kMoveAction); },
        [this](const auto& goal_handle) {
            AcceptGoal(goal_handle,
                [this, goal_handle](std::uint64_t goal_id) { ExecuteMove(goal_handle, goal_id); });
        });

    const auto kGraspAction = GripperAction::kGrasp;
    this->grasp_action_server_ = rclcpp_action::create_server<Grasp>(
        this, "~/grasp",
        [this, kGraspAction](auto /*uuid*/, auto /*goal*/) { return HandleGoal(kGraspAction); },
        [this, kGraspAction](const auto& /*goal_handle*/) { return HandleCancel(kGraspAction); },
        [this](const auto& goal_handle) {
            AcceptGoal(goal_handle,
                [this, goal_handle](std::uint64_t goal_id) { ExecuteGrasp(goal_handle, goal_id); });
        });

    const auto kGripperCommandAction = GripperAction::kGripperCommand;
    this->gripper_command_action_server_ = rclcpp_action::create_server<GripperCommand>(
        this, "~/gripper_action",
        [this, kGripperCommandAction](
            auto /*uuid*/, auto /*goal*/) { return HandleGoal(kGripperCommandAction); },
        [this, kGripperCommandAction](
            const auto& /*goal_handle*/) { return HandleCancel(kGripperCommandAction); },
        [this](const auto& goal_handle) {
            AcceptGoal(goal_handle, [this, goal_handle](std::uint64_t goal_id) {
                ExecuteGripperCommand(goal_handle, goal_id);
            });
        });

    this->gripper_joint_states_publisher_
        = this->create_publisher<sensor_msgs::msg::JointState>("~/gripper_joint_states", 1);
    this->state_publish_timer_ = this->create_wall_timer(
        rclcpp::WallRate(kStatePublishRate).period(), [this]() { return PublishGripperStates(); });

    // One worker runs the accepted goals, see AcceptGoal()
    goal_worker_ = std::thread(&GripperActionServer::GoalWorkerLoop, this);

    auto ready_msg = std_msgs::msg::Bool();
    ready_msg.data = true;
    this->gripper_ready_publisher_->publish(ready_msg);
    RCLCPP_INFO(this->get_logger(), "Published gripper readiness on ~/ready");
}

GripperActionServer::~GripperActionServer()
{
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        shutting_down_ = true;
    }
    goal_cv_.notify_all();
    if (goal_worker_.joinable()) {
        goal_worker_.join();
    }
    // End a goal still waiting for the worker here: a goal handle destroyed while active
    // publishes its result from its destructor, which throws once the context is shut down
    if (pending_goal_) {
        pending_goal_->preempt();
        pending_goal_.reset();
    }
}

template <typename T>
void GripperActionServer::AcceptGoal(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle,
    const std::function<void(std::uint64_t)>& execute)
{
    std::optional<GoalJob> replaced;
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        // Numbered here, on the executor thread, so that goals run in the order they were accepted
        const auto goal_id = ++active_goal_id_;
        replaced = std::exchange(
            pending_goal_, GoalJob {goal_id, [execute, goal_id]() { execute(goal_id); },
                               [this, goal_handle]() { AbortPreempted(goal_handle); }});
    }
    // Wakes the worker, and the goal it runs if any, which then ends as preempted
    goal_cv_.notify_all();
    if (replaced) {
        replaced->preempt();
    }
}

template <typename T>
void GripperActionServer::AbortPreempted(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle)
{
    auto result = std::make_shared<typename T::Result>();
    if constexpr (!std::is_same_v<T, GripperCommand>) {
        result->success = false;
        result->error = "Preempted by a newer gripper goal or a stop request";
    }
    RCLCPP_DEBUG(this->get_logger(),
        "Gripper goal was preempted by a newer goal or a stop request before it started");
    AbortGoal(goal_handle, result);
}

template <typename T>
void GripperActionServer::AbortGoal(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle,
    const std::shared_ptr<typename T::Result>& result)
{
    // abort() marks the goal as ended before it publishes the result, which throws once the
    // context is shut down. A goal handle left active would publish from its destructor instead,
    // where the exception ends the node, so every goal must end through here or another result.
    try {
        goal_handle->abort(result);
    } catch (const std::exception& e) {
        RCLCPP_DEBUG(
            this->get_logger(), "Could not publish the gripper goal's result: %s", e.what());
    }
}

void GripperActionServer::GoalWorkerLoop()
{
    while (true) {
        GoalJob job;
        {
            std::unique_lock<std::mutex> lock(goal_mutex_);
            goal_cv_.wait(lock, [this]() { return shutting_down_ || pending_goal_.has_value(); });
            if (shutting_down_) {
                return;
            }
            job = std::move(*pending_goal_);
            pending_goal_.reset();
        }
        // An exception must not end the worker, which would leave later goals unanswered
        try {
            if (job.goal_id != active_goal_id_) {
                job.preempt();
            } else {
                job.execute();
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Gripper goal failed: %s", e.what());
            // Ends the goal if it is still active; aborting an ended goal throws and is ignored
            job.preempt();
        }
    }
}

void GripperActionServer::SleepUnlessPreempted(std::uint64_t goal_id)
{
    std::unique_lock<std::mutex> lock(goal_mutex_);
    goal_cv_.wait_for(lock, feedback_period_,
        [this, goal_id]() { return shutting_down_ || active_goal_id_ != goal_id; });
}

std::string GripperActionServer::GetGripperActionName(GripperAction action)
{
    switch (action) {
        case GripperAction::kGrasp:
            return {"Grasping"};
        case GripperAction::kMove:
            return {"Moving"};
        case GripperAction::kGripperCommand:
            return {"GripperCommand"};
        default:
            throw std::invalid_argument("Invalid gripper action");
    }
}

rclcpp_action::CancelResponse GripperActionServer::HandleCancel(GripperAction action)
{
    const auto action_name = GetGripperActionName(action);
    RCLCPP_INFO(this->get_logger(), "Canceling %s action", action_name.c_str());
    return rclcpp_action::CancelResponse::ACCEPT;
}

rclcpp_action::GoalResponse GripperActionServer::HandleGoal(GripperAction action)
{
    const auto action_name = GetGripperActionName(action);
    RCLCPP_DEBUG(this->get_logger(), "Received %s action request", action_name.c_str());
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

double GripperActionServer::ClampToGripperRange(
    double value, double min, double max, const char* what) const
{
    // No limits reported, or a 0 the RDK rejects with its own message
    if (max <= 0.0 || value == 0.0) {
        return value;
    }
    const double clamped = std::copysign(std::clamp(std::abs(value), min, max), value);
    if (clamped != value) {
        RCLCPP_WARN(this->get_logger(), "Gripper %s %.3f is outside [%.3f, %.3f], using %.3f", what,
            value, min, max, clamped);
    }
    return clamped;
}

void GripperActionServer::ExecuteMove(
    const std::shared_ptr<GoalHandleMove>& goal_handle, std::uint64_t goal_id)
{
    const auto goal = goal_handle->get_goal();
    const double width = goal->width;
    const double velocity
        = ClampToGripperRange(goal->velocity > 0.0 ? goal->velocity : default_velocity_,
            gripper_params_.min_vel, gripper_params_.max_vel, "velocity");
    const double max_force
        = ClampToGripperRange(goal->max_force > 0.0 ? goal->max_force : default_max_force_,
            gripper_params_.min_force, gripper_params_.max_force, "force");
    auto command = [this, width, velocity, max_force]() {
        gripper_->Move(joint_group_, width, velocity, max_force);
    };
    ExecuteCommand(goal_handle, goal_id, GripperAction::kMove, command, width, velocity);
}

void GripperActionServer::ExecuteGrasp(
    const std::shared_ptr<GoalHandleGrasp>& goal_handle, std::uint64_t goal_id)
{
    const double force = ClampToGripperRange(goal_handle->get_goal()->force,
        gripper_params_.min_force, gripper_params_.max_force, "force");
    auto command = [this, force]() { gripper_->Grasp(joint_group_, force); };
    ExecuteCommand(goal_handle, goal_id, GripperAction::kGrasp, command, std::nullopt,
        ClampToGripperRange(
            default_velocity_, gripper_params_.min_vel, gripper_params_.max_vel, "velocity"));
}

template <typename T>
void GripperActionServer::ExecuteCommand(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>>& goal_handle, std::uint64_t goal_id,
    GripperAction action, const std::function<void()>& command, std::optional<double> target_width,
    double velocity)
{
    const auto action_name = GetGripperActionName(action);
    RCLCPP_DEBUG(this->get_logger(), "Gripper %s action has been received", action_name.c_str());

    auto result = std::make_shared<typename T::Result>();
    try {
        command();
    } catch (const std::exception& e) {
        result->success = false;
        result->error = e.what();
        RCLCPP_ERROR(
            this->get_logger(), "Gripper %s action has failed: %s", action_name.c_str(), e.what());
        goal_handle->abort(result);
        return;
    }

    flexiv::rdk::GripperStates states;
    const auto completion = WaitForCompletion(
        goal_id, target_width, velocity, [&goal_handle]() { return goal_handle->is_canceling(); },
        [&goal_handle](const flexiv::rdk::GripperStates& current) {
            auto feedback = std::make_shared<typename T::Feedback>();
            feedback->current_width = current.width;
            feedback->current_force = current.force;
            feedback->moving = current.is_moving;
            goal_handle->publish_feedback(feedback);
        },
        states);

    switch (completion) {
        case Completion::kShutdown:
            AbortGoal(goal_handle, result);
            return;
        case Completion::kCanceled:
            result->success = false;
            result->error = "Canceled";
            RCLCPP_INFO(
                this->get_logger(), "Gripper %s action has been canceled", action_name.c_str());
            goal_handle->canceled(result);
            return;
        case Completion::kReachedGoal:
            result->success = true;
            RCLCPP_INFO(this->get_logger(),
                "Gripper %s action has been completed, width: %.4f m, force: %.2f N",
                action_name.c_str(), states.width, states.force);
            goal_handle->succeed(result);
            return;
        case Completion::kStalled:
            result->error = "Gripper stopped at width " + std::to_string(states.width)
                            + " m before reaching the target width "
                            + std::to_string(target_width.value_or(0.0)) + " m";
            break;
        case Completion::kTimedOut:
            result->error = "Gripper did not finish within the action timeout";
            break;
        case Completion::kPreempted:
            result->error = "Preempted by a newer gripper goal or a stop request";
            break;
        case Completion::kNoMotion:
            result->error
                = "The gripper did not move. Grasp requires a gripper that supports "
                  "direct force control";
            break;
    }
    result->success = false;
    // Being replaced by a newer goal is expected, e.g. when goals are streamed
    if (completion == Completion::kPreempted) {
        RCLCPP_DEBUG(this->get_logger(), "Gripper %s action has been preempted: %s",
            action_name.c_str(), result->error.c_str());
    } else {
        RCLCPP_ERROR(this->get_logger(), "Gripper %s action has failed: %s", action_name.c_str(),
            result->error.c_str());
    }
    goal_handle->abort(result);
}

void GripperActionServer::ExecuteGripperCommand(
    const std::shared_ptr<GoalHandleGripperCommand>& goal_handle, std::uint64_t goal_id)
{
    const auto action_name = GetGripperActionName(GripperAction::kGripperCommand);
    RCLCPP_DEBUG(this->get_logger(), "Gripper %s action has been received", action_name.c_str());

    const auto goal = goal_handle->get_goal();
    const double target_width = goal->command.position;
    const double max_force = ClampToGripperRange(
        goal->command.max_effort > 0.0 ? goal->command.max_effort : default_max_force_,
        gripper_params_.min_force, gripper_params_.max_force, "force");
    const double velocity = ClampToGripperRange(
        default_velocity_, gripper_params_.min_vel, gripper_params_.max_vel, "velocity");

    auto result = std::make_shared<GripperCommand::Result>();
    const auto fill_result = [&result](const flexiv::rdk::GripperStates& states) {
        result->position = states.width;
        result->effort = states.force;
    };

    const double max_width = gripper_params_.max_width;
    if (target_width > max_width || target_width < 0) {
        RCLCPP_ERROR(this->get_logger(), "Invalid gripper target width: %f. Max width = %f",
            target_width, max_width);
        flexiv::rdk::GripperStates states;
        ReadGripperStates(states);
        fill_result(states);
        goal_handle->abort(result);
        return;
    }

    try {
        gripper_->Move(joint_group_, target_width, velocity, max_force);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(
            this->get_logger(), "Gripper %s action has failed: %s", action_name.c_str(), e.what());
        flexiv::rdk::GripperStates states;
        ReadGripperStates(states);
        fill_result(states);
        goal_handle->abort(result);
        return;
    }

    flexiv::rdk::GripperStates states;
    const auto completion = WaitForCompletion(
        goal_id, target_width, velocity, [&goal_handle]() { return goal_handle->is_canceling(); },
        [&goal_handle](const flexiv::rdk::GripperStates& current) {
            auto feedback = std::make_shared<GripperCommand::Feedback>();
            feedback->position = current.width;
            feedback->effort = current.force;
            goal_handle->publish_feedback(feedback);
        },
        states);
    fill_result(states);

    switch (completion) {
        case Completion::kShutdown:
            AbortGoal(goal_handle, result);
            return;
        case Completion::kCanceled:
            RCLCPP_INFO(
                this->get_logger(), "Gripper %s action has been canceled", action_name.c_str());
            goal_handle->canceled(result);
            return;
        case Completion::kReachedGoal:
            result->reached_goal = true;
            RCLCPP_INFO(
                this->get_logger(), "Gripper %s action has been completed", action_name.c_str());
            goal_handle->succeed(result);
            return;
        case Completion::kStalled:
            // Blocked by an object, the usual outcome when closing on it to grasp
            result->stalled = true;
            RCLCPP_INFO(this->get_logger(),
                "Gripper %s action stalled at width %.4f m (target %.4f m), force: %.2f N",
                action_name.c_str(), states.width, target_width, states.force);
            goal_handle->succeed(result);
            return;
        case Completion::kTimedOut:
            RCLCPP_ERROR(this->get_logger(),
                "Gripper %s action has failed: did not finish within the action timeout",
                action_name.c_str());
            break;
        case Completion::kPreempted:
            RCLCPP_DEBUG(this->get_logger(),
                "Gripper %s action has been preempted by a newer goal or a stop request",
                action_name.c_str());
            break;
        case Completion::kNoMotion:
            RCLCPP_ERROR(this->get_logger(),
                "Gripper %s action has failed: the gripper did not move", action_name.c_str());
            break;
    }
    goal_handle->abort(result);
}

GripperActionServer::Completion GripperActionServer::WaitForCompletion(std::uint64_t goal_id,
    std::optional<double> target_width, double velocity, const std::function<bool()>& is_canceling,
    const std::function<void(const flexiv::rdk::GripperStates&)>& publish_feedback,
    flexiv::rdk::GripperStates& final_states)
{
    using Clock = std::chrono::steady_clock;
    const auto start = Clock::now();
    const auto deadline = start + action_timeout_;

    // Long enough for the fingers to cover the width tolerance even at a low velocity
    const auto steady_time = std::max<std::chrono::nanoseconds>(
        kSettleTime, ToNanoseconds(velocity > 0.0 ? 2.0 * width_tolerance_ / velocity : 0.0));

    flexiv::rdk::GripperStates initial;
    while (!ReadGripperStates(initial)) {
        if (!rclcpp::ok() || shutting_down_) {
            return Completion::kShutdown;
        }
        if (active_goal_id_ != goal_id) {
            return Completion::kPreempted;
        }
        if (Clock::now() >= deadline) {
            return Completion::kTimedOut;
        }
        SleepUnlessPreempted(goal_id);
    }
    bool states_changed = false;
    double reference_width = initial.width;
    auto last_width_change = start;

    while (true) {
        SleepUnlessPreempted(goal_id);
        const bool states_read = ReadGripperStates(final_states);
        const auto now = Clock::now();

        if (!rclcpp::ok() || shutting_down_) {
            return Completion::kShutdown;
        }
        if (active_goal_id_ != goal_id) {
            return Completion::kPreempted;
        }
        if (!states_read) {
            if (now >= deadline) {
                return Completion::kTimedOut;
            }
            continue;
        }
        if (is_canceling()) {
            try {
                gripper_->Stop(joint_group_);
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "Failed to stop the gripper: %s", e.what());
            }
            ReadGripperStates(final_states);
            return Completion::kCanceled;
        }
        publish_feedback(final_states);

        states_changed = states_changed || final_states.width != initial.width
                         || final_states.force != initial.force
                         || final_states.is_moving != initial.is_moving;

        if (std::abs(final_states.width - reference_width) > width_tolerance_) {
            reference_width = final_states.width;
            last_width_change = now;
        }
        // Also accept a steady width, in case is_moving stays set while holding force
        const bool stopped = !final_states.is_moving || now - last_width_change >= steady_time;
        const bool settled = now - start >= kSettleTime;

        if (target_width) {
            const bool at_target = std::abs(final_states.width - *target_width) <= width_tolerance_;
            if (stopped && at_target) {
                return Completion::kReachedGoal;
            }
            if (stopped && settled) {
                return Completion::kStalled;
            }
        } else if (stopped && settled) {
            // A grasp that moves nothing was ignored, e.g. without direct force control support
            return states_changed ? Completion::kReachedGoal : Completion::kNoMotion;
        }

        if (now >= deadline) {
            return Completion::kTimedOut;
        }
    }
}

void GripperActionServer::StopServiceCallback(const std::shared_ptr<Trigger::Response>& response)
{
    RCLCPP_INFO(this->get_logger(), "Stopping the gripper...");
    std::optional<GoalJob> dropped;
    {
        std::lock_guard<std::mutex> lock(goal_mutex_);
        ++active_goal_id_;
        dropped = std::exchange(pending_goal_, std::nullopt);
    }
    goal_cv_.notify_all();
    if (dropped) {
        dropped->preempt();
    }
    try {
        gripper_->Stop(joint_group_);
        response->success = true;
        RCLCPP_INFO(this->get_logger(), "Gripper has been stopped");
    } catch (const std::exception& e) {
        response->success = false;
        response->message = e.what();
        RCLCPP_ERROR(this->get_logger(), "Failed to stop the gripper: %s", e.what());
    }
}

bool GripperActionServer::ReadGripperStates(flexiv::rdk::GripperStates& states)
{
    // Since RDK v2.2 states() throws while the states are not available yet, or do not match the
    // enabled grippers, e.g. right after Enable() or after another RDK instance changed them. Its
    // callers run on timers and in detached threads, where an exception would end the node.
    try {
        states = gripper_->states().at(joint_group_);
        return true;
    } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Gripper states are not available: %s", e.what());
        return false;
    }
}

void GripperActionServer::PublishGripperStates()
{
    std::lock_guard<std::mutex> lock(gripper_states_mutex_);
    if (!ReadGripperStates(this->current_gripper_states_)) {
        return;
    }
    // Modify the gripper joint states based on the mounted gripper type
    // The gripper joint states below is for the Flexiv Grav GN-01 gripper
    sensor_msgs::msg::JointState gripper_joint_states;
    gripper_joint_states.header.stamp = this->now();
    gripper_joint_states.name.push_back(this->gripper_joint_names_[0]);
    gripper_joint_states.position.push_back(this->current_gripper_states_.width);
    gripper_joint_states.velocity.push_back(0.0);
    gripper_joint_states.effort.push_back(this->current_gripper_states_.force);
    this->gripper_joint_states_publisher_->publish(gripper_joint_states);
}

} // namespace flexiv_gripper

RCLCPP_COMPONENTS_REGISTER_NODE(flexiv_gripper::GripperActionServer)
