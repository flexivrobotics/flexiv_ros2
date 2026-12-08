/**
 * @file command_claims.hpp
 * @brief Which combinations of claimed command interfaces one RDK control mode can serve. Pure, so
 * that it can be tested without a robot.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 * @author Flexiv
 */

#ifndef FLEXIV_HARDWARE__COMMAND_CLAIMS_HPP_
#define FLEXIV_HARDWARE__COMMAND_CLAIMS_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace flexiv_hardware {

/**
 * ROS 2 joint command interface types that this hardware interface can claim and drive.
 * kInterfaceNone means the group is unclaimed.
 */
enum CommandInterfaceType : uint8_t
{
    kInterfaceNone = 0,
    kInterfacePosition,
    kInterfaceVelocity,
    kInterfaceEffort,
};

/** The command interface a joint group is claimed with, and whether it is the external axes. */
struct JointGroupClaim
{
    uint8_t interface = kInterfaceNone;
    bool external_axis = false;
};

/**
 * @brief [Non-blocking] Check that the claims a controller switch would leave can be served by one
 * RDK control mode, which applies to the whole robot.
 * @param[in] groups The claim of every joint group after the switch.
 * @param[in] cartesian Whether the Cartesian interfaces are claimed after the switch.
 * @return Empty if they can, otherwise why not.
 * @note In RT_JOINT_TORQUE the arms take torques only, but the external axes take a torque or a
 * position command, with their gravity compensation always enabled for the latter. So while the
 * arms are in effort control, the external axes may be claimed with effort or position, or left
 * unclaimed, in which case the driver holds them where they are.
 * @note In the Cartesian motion-force modes the external axes take position commands, and the
 * Cartesian motion of the arms compensates for them. So while the Cartesian interfaces are claimed,
 * the external axes may be claimed with position, or left unclaimed to hold them.
 */
std::string CheckCommandClaims(const std::vector<JointGroupClaim>& groups, bool cartesian);

} /* namespace flexiv_hardware */

#endif /* FLEXIV_HARDWARE__COMMAND_CLAIMS_HPP_ */
