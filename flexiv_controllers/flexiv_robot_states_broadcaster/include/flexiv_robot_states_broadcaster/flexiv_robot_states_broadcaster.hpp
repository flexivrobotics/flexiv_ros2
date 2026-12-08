/**
 * @file flexiv_robot_states_broadcaster.hpp
 * @brief Header file for FlexivRobotStatesBroadcaster class
 * @copyright Copyright (C) 2016-2024 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_ROBOT_STATES_BROADCASTER__FLEXIV_ROBOT_STATES_BROADCASTER_HPP_
#define FLEXIV_ROBOT_STATES_BROADCASTER__FLEXIV_ROBOT_STATES_BROADCASTER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "flexiv_msgs/msg/robot_states.hpp"
#include "flexiv_robot_states_broadcaster/flexiv_robot_states.hpp"
#include "flexiv_robot_states_broadcaster/flexiv_robot_states_broadcaster_parameters.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace flexiv_robot_states_broadcaster {
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

const std::string kRobotStatesTopic = "/flexiv_robot_states";
const std::string kTcpPoseTopic = "/tcp_pose";
const std::string kTcpTwistTopic = "/tcp_twist";
const std::string kFlangePoseTopic = "/flange_pose";
const std::string kRawFTSensorTopic = "/raw_ft_sensor_wrench";
const std::string kTcpWrenchLocalTopic = "/tcp_wrench_local";
const std::string kTcpWrenchTopic = "/tcp_wrench";
const std::string kTfTopic = "/tf";

class FlexivRobotStatesBroadcaster : public controller_interface::ControllerInterface
{
public:
    FlexivRobotStatesBroadcaster();

    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    controller_interface::return_type update(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

    CallbackReturn on_init() override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

    CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

protected:
    std::shared_ptr<ParamListener> param_listener_;
    Params params_;

    std::unique_ptr<semantic_components::FlexivRobotStates> flexiv_robot_states_;

    std::shared_ptr<rclcpp::Publisher<flexiv_msgs::msg::RobotStates>>
        flexiv_robot_states_publisher_;
    using StatePublisher = realtime_tools::RealtimePublisher<flexiv_msgs::msg::RobotStates>;
    std::shared_ptr<StatePublisher> realtime_flexiv_robot_states_publisher_;
    flexiv_msgs::msg::RobotStates robot_states_msg_;

    using PoseStampedPublisher = rclcpp::Publisher<geometry_msgs::msg::PoseStamped>;
    std::shared_ptr<PoseStampedPublisher> tcp_pose_publisher_;
    std::shared_ptr<PoseStampedPublisher> flange_pose_publisher_;

    using TwistStampedPublisher = rclcpp::Publisher<geometry_msgs::msg::TwistStamped>;
    std::shared_ptr<TwistStampedPublisher> tcp_twist_publisher_;

    using WrenchStampedPublisher = rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>;
    std::shared_ptr<WrenchStampedPublisher> raw_ft_sensor_publisher_;
    std::shared_ptr<WrenchStampedPublisher> tcp_wrench_local_publisher_;
    std::shared_ptr<WrenchStampedPublisher> tcp_wrench_publisher_;

    // The TCP as a TF frame below the flange, from the measured flange and TCP poses
    using TfPublisher = realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>;
    std::shared_ptr<rclcpp::Publisher<tf2_msgs::msg::TFMessage>> tf_publisher_;
    std::shared_ptr<TfPublisher> realtime_tf_publisher_;
    tf2_msgs::msg::TFMessage tf_msg_;
};

} /* namespace flexiv_robot_states_broadcaster */

#endif /* FLEXIV_ROBOT_STATES_BROADCASTER__FLEXIV_ROBOT_STATES_BROADCASTER_HPP_ */
