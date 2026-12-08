/**
 * @file test_command_claims.cpp
 * @brief Unit tests for which claimed command interfaces one RDK control mode can serve. Needs no
 * robot connection.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#include <vector>

#include <gtest/gtest.h>

#include "flexiv_hardware/command_claims.hpp"

using flexiv_hardware::CheckCommandClaims;
using flexiv_hardware::JointGroupClaim;
using flexiv_hardware::kInterfaceEffort;
using flexiv_hardware::kInterfaceNone;
using flexiv_hardware::kInterfacePosition;
using flexiv_hardware::kInterfaceVelocity;

namespace {

JointGroupClaim Arm(uint8_t interface)
{
    return {interface, false};
}

JointGroupClaim Torso(uint8_t interface)
{
    return {interface, true};
}

/** A MICO robot: the torso first, then the left and right arm, as the driver orders them. */
std::vector<JointGroupClaim> Mico(uint8_t torso, uint8_t left, uint8_t right)
{
    return {Torso(torso), Arm(left), Arm(right)};
}

bool Accepted(const std::vector<JointGroupClaim>& groups, bool cartesian = false)
{
    return CheckCommandClaims(groups, cartesian).empty();
}

}

TEST(CommandClaims, NothingClaimedIsAccepted)
{
    EXPECT_TRUE(Accepted(Mico(kInterfaceNone, kInterfaceNone, kInterfaceNone)));
}

TEST(CommandClaims, MotionInterfacesMixFreely)
{
    EXPECT_TRUE(Accepted(Mico(kInterfacePosition, kInterfacePosition, kInterfacePosition)));
    EXPECT_TRUE(Accepted(Mico(kInterfaceNone, kInterfacePosition, kInterfaceVelocity)));
    EXPECT_TRUE(Accepted(Mico(kInterfaceVelocity, kInterfaceNone, kInterfacePosition)));
}

TEST(CommandClaims, EffortOnEveryGroupIsAccepted)
{
    EXPECT_TRUE(Accepted(Mico(kInterfaceEffort, kInterfaceEffort, kInterfaceEffort)));
    EXPECT_TRUE(Accepted({Arm(kInterfaceEffort)}));
    EXPECT_TRUE(Accepted({Arm(kInterfaceEffort), Arm(kInterfaceEffort)}));
}

TEST(CommandClaims, TorsoMayBeHeldWhileTheArmsAreInEffort)
{
    EXPECT_TRUE(Accepted(Mico(kInterfaceNone, kInterfaceEffort, kInterfaceEffort)));
}

TEST(CommandClaims, TorsoMayFollowItsPositionControllerWhileTheArmsAreInEffort)
{
    EXPECT_TRUE(Accepted(Mico(kInterfacePosition, kInterfaceEffort, kInterfaceEffort)));
}

TEST(CommandClaims, TorsoTakesNoVelocityCommandsInEffortControl)
{
    EXPECT_FALSE(Accepted(Mico(kInterfaceVelocity, kInterfaceEffort, kInterfaceEffort)));
}

TEST(CommandClaims, EveryArmMustBeInEffortControl)
{
    // An arm sent no command keeps its last one
    EXPECT_FALSE(Accepted(Mico(kInterfaceEffort, kInterfaceEffort, kInterfaceNone)));
    EXPECT_FALSE(Accepted(Mico(kInterfaceNone, kInterfaceNone, kInterfaceEffort)));
    EXPECT_FALSE(Accepted({Arm(kInterfaceEffort), Arm(kInterfaceNone)}));
    // Torso effort alone leaves both arms without commands
    EXPECT_FALSE(Accepted(Mico(kInterfaceEffort, kInterfaceNone, kInterfaceNone)));
}

TEST(CommandClaims, ArmEffortAndArmMotionNeedTwoControlModes)
{
    EXPECT_FALSE(Accepted(Mico(kInterfaceNone, kInterfaceEffort, kInterfacePosition)));
    EXPECT_FALSE(Accepted(Mico(kInterfacePosition, kInterfaceVelocity, kInterfaceEffort)));
    EXPECT_FALSE(Accepted(Mico(kInterfaceEffort, kInterfacePosition, kInterfacePosition)));
}

TEST(CommandClaims, CartesianControlExcludesTheJointControllersOfTheArms)
{
    EXPECT_TRUE(Accepted(Mico(kInterfaceNone, kInterfaceNone, kInterfaceNone), true));
    EXPECT_FALSE(Accepted(Mico(kInterfaceNone, kInterfacePosition, kInterfaceNone), true));
    EXPECT_FALSE(Accepted(Mico(kInterfaceNone, kInterfaceNone, kInterfaceVelocity), true));
    EXPECT_FALSE(Accepted(Mico(kInterfaceNone, kInterfaceEffort, kInterfaceEffort), true));
    EXPECT_FALSE(Accepted({Arm(kInterfacePosition)}, true));
}

TEST(CommandClaims, TorsoMayFollowItsPositionControllerInCartesianControl)
{
    EXPECT_TRUE(Accepted(Mico(kInterfacePosition, kInterfaceNone, kInterfaceNone), true));
}

TEST(CommandClaims, TorsoTakesOnlyPositionCommandsInCartesianControl)
{
    EXPECT_FALSE(Accepted(Mico(kInterfaceVelocity, kInterfaceNone, kInterfaceNone), true));
    EXPECT_FALSE(Accepted(Mico(kInterfaceEffort, kInterfaceNone, kInterfaceNone), true));
}

TEST(CommandClaims, EveryRefusalSaysWhy)
{
    EXPECT_NE(
        CheckCommandClaims(Mico(kInterfaceVelocity, kInterfaceEffort, kInterfaceEffort), false)
            .find("position"),
        std::string::npos);
    EXPECT_NE(CheckCommandClaims(Mico(kInterfaceNone, kInterfaceEffort, kInterfaceNone), false)
                  .find("every arm"),
        std::string::npos);
}
