/**
 * @file test_recovery_node.cpp
 * @brief Unit tests for the error recovery action of RecoveryNode: when it is offered, and that
 * the node cannot be released while a recovery sequence still calls into the robot. Needs no robot
 * connection.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "flexiv_hardware/fault_recovery.hpp"
#include "flexiv_hardware/recovery_node.hpp"

using flexiv::rdk::OperationalStatus;
using flexiv_hardware::DriverStatus;
using flexiv_hardware::RecoveryNode;
using flexiv_hardware::RobotSystemControl;
using ErrorRecovery = flexiv_msgs::action::ErrorRecovery;
using namespace std::chrono_literals;

namespace {

/**
 * @brief A faulted robot whose ClearFault() blocks for a while, as the RDK's does, then clears the
 * fault. Every field is atomic, since the recovery sequence reads them from its own thread.
 */
class FaultedRobot : public RobotSystemControl
{
public:
    std::atomic<bool> fault_ {true};
    std::atomic<bool> operational_ {false};
    std::chrono::milliseconds clear_fault_duration_ {0};

    std::atomic<int> clear_fault_calls {0};
    std::atomic<int> clear_fault_returns {0};

    bool connected() const override { return true; }
    bool fault() const override { return fault_; }
    bool operational() const override { return operational_; }
    bool estop_released() const override { return true; }
    bool recovery() const override { return false; }
    bool reduced() const override { return false; }
    bool reached_timeliness_failure_limit() const override { return false; }
    OperationalStatus operational_status() const override
    {
        if (operational_) {
            return OperationalStatus::READY;
        }
        return fault_ ? OperationalStatus::MINOR_FAULT : OperationalStatus::NOT_SERVO_ON;
    }
    flexiv::rdk::Mode mode() const override { return flexiv::rdk::Mode::IDLE; }
    std::vector<flexiv::rdk::RobotEvent> event_log() const override { return {}; }

    void Stop() override { }

    bool ClearFault() override
    {
        ++clear_fault_calls;
        std::this_thread::sleep_for(clear_fault_duration_);
        fault_ = false;
        ++clear_fault_returns;
        return true;
    }

    void ServoOn() override { operational_ = true; }
};

class RecoveryNodeTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        rclcpp::init(0, nullptr);
        status_ = std::make_shared<DriverStatus>();
        node_ = std::make_shared<RecoveryNode>("Enlight-L-000000", robot_, status_);
        client_node_ = std::make_shared<rclcpp::Node>("recovery_test_client");
        client_ = rclcpp_action::create_client<ErrorRecovery>(
            client_node_, "/Enlight_L_000000/flexiv_recovery_node/error_recovery");
        executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
        executor_->add_node(node_);
        executor_->add_node(client_node_);
        spin_thread_ = std::thread {[this]() { executor_->spin(); }};
        ASSERT_TRUE(client_->wait_for_action_server(5s));
    }

    void TearDown() override
    {
        ReleaseNode();
        rclcpp::shutdown();
    }

    /**
     * Release the node the way FlexivHardwareInterface::Disconnect() does. The executor is stopped
     * first, as Humble's Disconnect() does: removing a node from a spinning multi-threaded executor
     * is not safe on every ROS 2 release, and the recovery sequence needs no executor to finish.
     */
    void ReleaseNode()
    {
        executor_->cancel();
        if (spin_thread_.joinable()) {
            spin_thread_.join();
        }
        if (node_) {
            executor_->remove_node(node_);
            node_.reset();
        }
    }

    /** Send a goal and wait for the server's response; nullptr if it was rejected. */
    rclcpp_action::ClientGoalHandle<ErrorRecovery>::SharedPtr SendGoal()
    {
        auto future = client_->async_send_goal(ErrorRecovery::Goal());
        if (future.wait_for(5s) != std::future_status::ready) {
            ADD_FAILURE() << "No goal response";
            return nullptr;
        }
        return future.get();
    }

    FaultedRobot robot_;
    std::shared_ptr<DriverStatus> status_;
    std::shared_ptr<RecoveryNode> node_;
    rclcpp::Node::SharedPtr client_node_;
    rclcpp_action::Client<ErrorRecovery>::SharedPtr client_;
    std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
    std::thread spin_thread_;
};

}

TEST_F(RecoveryNodeTest, RecoveryIsRefusedWhileTheHardwareIsNotActive)
{
    // As while on_activate() is still clearing a fault itself, or after it failed
    status_->hardware_active.store(false);

    EXPECT_EQ(SendGoal(), nullptr);
    std::this_thread::sleep_for(300ms);
    EXPECT_EQ(robot_.clear_fault_calls.load(), 0);
}

TEST_F(RecoveryNodeTest, RecoveryRunsOnceTheHardwareIsActive)
{
    status_->hardware_active.store(true);

    auto goal_handle = SendGoal();
    ASSERT_NE(goal_handle, nullptr);
    auto result = client_->async_get_result(goal_handle);
    ASSERT_EQ(result.wait_for(10s), std::future_status::ready);
    EXPECT_TRUE(result.get().result->success);
    EXPECT_EQ(robot_.clear_fault_calls.load(), 1);
    EXPECT_FALSE(robot_.fault());
    EXPECT_TRUE(robot_.operational());
}

TEST_F(RecoveryNodeTest, ReleasingTheNodeWaitsForARunningRecovery)
{
    status_->hardware_active.store(true);
    robot_.clear_fault_duration_ = 500ms;

    ASSERT_NE(SendGoal(), nullptr);
    // Wait until the sequence is blocked inside ClearFault()
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (robot_.clear_fault_calls.load() == 0 && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(10ms);
    }
    ASSERT_EQ(robot_.clear_fault_calls.load(), 1);

    // The robot is released right after the node, so the node must not be gone before the
    // sequence is done calling into it
    ReleaseNode();
    EXPECT_EQ(robot_.clear_fault_returns.load(), 1);
}
