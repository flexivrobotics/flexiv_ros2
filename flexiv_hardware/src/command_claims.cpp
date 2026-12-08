/**
 * @file command_claims.cpp
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#include "flexiv_hardware/command_claims.hpp"

namespace flexiv_hardware {

std::string CheckCommandClaims(const std::vector<JointGroupClaim>& groups, bool cartesian)
{
    bool any_arm = false;
    bool any_effort = false;
    bool arm_motion = false;
    bool arm_idle = false;
    bool external_velocity = false;
    bool external_effort = false;
    for (const auto& group : groups) {
        any_effort |= group.interface == kInterfaceEffort;
        if (group.external_axis) {
            external_velocity |= group.interface == kInterfaceVelocity;
            external_effort |= group.interface == kInterfaceEffort;
        } else {
            any_arm |= group.interface != kInterfaceNone;
            arm_motion
                |= group.interface == kInterfacePosition || group.interface == kInterfaceVelocity;
            arm_idle |= group.interface == kInterfaceNone;
        }
    }

    // One RDK control mode applies to the whole robot, so the Cartesian, effort and
    // position/velocity interfaces of the arms cannot be in use at the same time. Position on one
    // arm and velocity on the other is fine: both are served by the same RDK control mode.
    if (cartesian) {
        // In the Cartesian modes the external axes take position commands, as they carry the
        // arms, whose Cartesian motion compensates for it
        if (any_arm) {
            return "A joint controller of an arm and a Cartesian controller cannot run at the same "
                   "time. Stop one before starting the other.";
        }
        if (external_velocity || external_effort) {
            return "In Cartesian control the external axes take position commands. Claim them "
                   "with the position interface, or leave them unclaimed to hold them.";
        }
        return {};
    }
    if (!any_effort) {
        return {};
    }
    if (arm_motion) {
        return "The effort interface needs RDK control mode RT_JOINT_TORQUE while the "
               "position/velocity interfaces of the arms need a motion control mode, and the RDK "
               "control mode applies to the whole robot.";
    }
    // The RDK keeps applying the last command to a joint group that is sent none, so an arm
    // released from effort control would keep its last torque.
    if (arm_idle) {
        return "Effort control requires every arm to be claimed with the effort interface. "
               "Only the external axes may instead be position-controlled, or left unclaimed to "
               "hold them.";
    }
    if (external_velocity) {
        return "In effort control the external axes take position commands, not velocity. Claim "
               "them with the position interface, or leave them unclaimed to hold them.";
    }
    return {};
}

} /* namespace flexiv_hardware */
