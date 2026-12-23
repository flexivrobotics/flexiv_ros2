# flexiv_hardware

`ros2_control` hardware interface for Flexiv Enlight and MICO robots, backed by Flexiv RDK v2.x.

`FlexivHardwareInterface` drives the whole robot through a single RDK connection, whether that
robot has one arm (Enlight-L), two arms (Enlight-LL, MICO-Core) or two arms plus a pan-tilt torso
(MICO-Plus, MICO-Ultra-D, MICO-Ultra-O). It exports position, velocity and effort command and state interfaces for
every joint, plus the 24 digital I/O ports and the per-joint-group Flexiv robot states, and the
Cartesian motion-force interfaces of each arm.

## Joint groups and controllers

The robot is commanded per RDK joint group: `ARM_1` (left, or the only arm), `ARM_2` (right) and
`EXT_AXIS` (the MICO-Plus/Ultra torso). A joint group is the unit the driver arbitrates on:

- A controller must claim every joint of a group, with one command interface type.
- Each group can be claimed by its own controller, so on a dual-arm robot
  `left_flexiv_arm_controller` and `right_flexiv_arm_controller` (and `flexiv_torso_controller`)
  accept and preempt goals independently. A group no controller claims holds its last position
  while the others move.
- One RDK control mode applies to the whole robot. Position on one group and velocity on another is
  fine, but the effort interface of the arms cannot be mixed with them, and it needs every arm
  claimed: an arm that is sent no command keeps its last one. The effort interface selects
  `RT_JOINT_TORQUE`, in which the external axes (the torso) may be claimed with effort, with
  position, so that `flexiv_torso_controller` keeps running while the arms are torque-controlled,
  or left unclaimed, in which case they hold where they were. Under a position command the robot
  holds them with gravity compensation, so they are never left floating under zero torque.
- The Cartesian interfaces of all arms are claimed together by one
  `cartesian_motion_force_controller`, and no joint controller of an arm may run alongside it. The
  external axes (the torso) carry the arms, whose Cartesian motion compensates for them: they may
  stay claimed by `flexiv_torso_controller` with the position interface and move while the TCPs
  hold their targets, or be left unclaimed, in which case they hold where they were.

## Real-time control modes

The `rdk_realtime_mode` hardware parameter (xacro and launch arg of the same name, default `false`)
selects between the non-real-time RDK modes and the real-time ones, which v2.x used before v2.2:

| Interface | `true` | `false` (default) |
| --------- | ------ | ----------------- |
| Position  | `RT_JOINT_POSITION` / `RT_JOINT_IMPEDANCE`, `ExecuteRtCmd()` | `NRT_JOINT_POSITION` / `NRT_JOINT_IMPEDANCE`, `ExecuteNrtCmd()` |
| Velocity  | same as position, commanded velocity as feed-forward | same as position |
| Cartesian | `RT_CARTESIAN_MOTION_FORCE`, `ExecuteRtCmd()` | `NRT_CARTESIAN_MOTION_FORCE`, `ExecuteNrtCmd()` |
| Effort    | `RT_JOINT_TORQUE` | `RT_JOINT_TORQUE` |

In a real-time mode the robot tracks each command directly, without its motion generator:

- The [joint motion limits](#joint-motion-limits) and the Cartesian motion limits do not apply, and
  `~/set_cartesian_motion_limits` is refused. The commands must already be smooth, as
  `joint_trajectory_controller` output at 1 kHz is.
- A command is streamed every cycle for every joint group. While a group's command is not finite,
  or no controller claims it, its last target is held rather than skipped.
- A command arriving late counts as a timeliness failure. Past the RDK limit the RDK logs a warning
  per command and keeps tracking, and by default (`withhold_on_timeliness_failure:=false`) the
  driver keeps streaming too, logging a warning each time the limit is reached. Tracking may
  degrade and the RDK warnings can flood the log; run on a PREEMPT_RT kernel with the controller
  manager at real-time priority to avoid both.
- `withhold_on_timeliness_failure:=true` makes the driver stop streaming instead: motion is withheld
  until the controllers are restarted, the same as after an [interruption](#step-3-restoring-a-control-mode).
  Use it only on a real-time capable host; elsewhere it trips within seconds of startup.
- While motion is withheld, the driver warns every 5 s that controller commands are ignored, and
  the trajectory controllers fail their goals (0.05 rad goal tolerance per joint) rather than
  reporting them as reached.

Velocity commands are integrated into a position target that leads the measured position by at
most 0.1 rad, in both modes.

## Joint motion limits

In the non-real-time modes the robot's motion generator chases each joint command within a velocity
and an acceleration limit:

- `max_vel` is each joint's URDF velocity limit.
- `max_acc` is the `max_joint_acceleration` hardware parameter (xacro arg of the same name),
  default 5.0 rad/s², the acceleration limit `flexiv_moveit_config` plans with.

## Error recovery

A fault stops the robot and drops it to `IDLE` control mode. The driver detects this, withholds all
commands, and publishes the reason. The hardware component stays `ACTIVE`, so topics, broadcasters
and the recovery interface remain available while the robot is faulted.

The interface is namespaced by the robot serial number with `-` replaced by `_`, matching the rest
of the package. For `Enlight-L-123456`:

| Type    | Name                                                              |
| ------- | ----------------------------------------------------------------- |
| Action  | `/Enlight_L_123456/flexiv_recovery_node/error_recovery`           |
| Service | `/Enlight_L_123456/flexiv_recovery_node/get_operational_status`   |
| Topic   | `/Enlight_L_123456/flexiv_recovery_node/operational_status`       |

`ClearFault()` and `ServoOn()` are not exposed directly.

### Step 1: Diagnosing a fault

```bash
ros2 topic echo /Enlight_L_123456/flexiv_recovery_node/operational_status
```

[`OperationalStatus.msg`](../flexiv_msgs/msg/OperationalStatus.msg) reports the robot's operational
status, the driver state, the control mode, the applicable recovery policy, a `message` naming the
required operator action, and `recent_events` — the robot's own error descriptions, probable causes
and recommended actions.

### Step 2: Clearing a fault

```bash
ros2 action send_goal /Enlight_L_123456/flexiv_recovery_node/error_recovery flexiv_msgs/action/ErrorRecovery "{}" --feedback
```

The sequence is `Stop` → `ClearFault` → `ServoOn` → wait for operational. Each step has its own deadline, so an unrecoverable robot fails with a message instead of hanging.

On success the robot is **operational and in `IDLE`**, and the result reports `requires_controller_restart: true`.

### Step 3: Restoring a control mode

Recovery does not restore the control mode. Restart the controller:

```bash
ros2 control switch_controllers --deactivate flexiv_arm_controller
ros2 control switch_controllers --activate flexiv_arm_controller
```

The controller manager in Humble refuses to deactivate and activate the same controller in one switch, so the restart takes two calls.

The switch triggers `perform_command_mode_switch()`, which calls `SwitchMode()` — e.g. `RT_JOINT_POSITION`, or `NRT_JOINT_POSITION` with `rdk_realtime_mode:=false`, for the position interface — and re-synchronizes the command buffer with the measured joint positions in the same step. In a joint impedance control mode it also re-applies whatever joint impedance properties were set, see [Joint impedance configuration](#joint-impedance-configuration).

**The restart is required after every interruption, not only after a recovery action.** Once the driver has left `READY` for any reason, motion stays withheld until a controller restart, even if the robot became operational again on its own or the operator resolved the condition in Flexiv Elements.

On a dual-arm robot each arm runs its own joint trajectory controller (`left_`/`right_flexiv_arm_controller`, plus `flexiv_torso_controller` on MICO-Plus/Ultra), so deactivate every controller that was running, then activate them together in one switch. A switch that starts some of them while another is left running is refused while motion is withheld: the controller left running would resume from its stale setpoint.

```bash
ros2 control switch_controllers \
  --deactivate left_flexiv_arm_controller right_flexiv_arm_controller
ros2 control switch_controllers \
  --activate left_flexiv_arm_controller right_flexiv_arm_controller
```

### Recovery policies

The action classifies `operational_status()` before acting, and refuses conditions that need a
human.

| Condition                                 | Policy             | Behavior                                                 |
| ----------------------------------------- | ------------------ | -------------------------------------------------------- |
| Robot is already ready                    | `NONE`             | Succeeds immediately, robot is left untouched            |
| Minor fault, critical fault, not servo on | `AUTO_RECOVERABLE` | Cleared and servoed on again                             |
| Booting, releasing brakes                 | `TRANSIENT`        | Servoed on, then waited out for up to 20 s               |
| E-stop pressed                            | `SAFETY_LOCKOUT`   | Refused. Release the E-stop                              |
| Recovery state                            | `WAIT_OPERATOR`    | Refused. Run the recovery operation in Flexiv Elements   |
| Reduced state                             | `WAIT_OPERATOR`    | Refused. The TCP crossed a safety plane                  |
| Manual or regular Auto mode               | `WAIT_OPERATOR`    | Refused. Switch to Auto (Remote) in Flexiv Elements      |
| Connection lost                           | `CONNECTION_LOST`  | Hardware component deactivates; reconfigure to reconnect |

Recovery state follows a joint position limit violation and cannot be cleared by `ClearFault()`.
Run the recovery operation in Flexiv Elements, then reboot the robot and restart the driver.

### Using ClearFault()

- One call handles both minor and critical faults. It returns as soon as the fault clears, so the
  timeout is only an upper bound. Minor faults clear in under 3 s, critical ones in under 30 s.
- It returns `false` on failure, it does not throw. `false` means a power cycle is needed.
- Clearing a critical fault without a power cycle needs a dedicated device, which may not be
  installed on older robot models.
- Call `estop_released()` before `ServoOn()`. `ServoOn()` throws `std::logic_error` when the E-stop
  is pressed.

## Joint impedance configuration

In the joint impedance control modes the robot tracks the streamed positions with its joint impedance controller instead of its position controller. Three properties of that controller can be set at runtime, one service per RDK call:

| RDK call | Service | Latched topic |
| -------- | ------- | ------------- |
| `SetJointImpedance()`    | `~/set_joint_impedance`     | `~/joint_impedance`     |
| `SetMaxContactTorque()`  | `~/set_max_contact_torque`  | `~/max_contact_torque`  |
| `SetJointInertiaScale()` | `~/set_joint_inertia_scale` | `~/joint_inertia_scale` |

The node is namespaced like the recovery interface, by the robot serial number with `-` replaced by
`_`. For `Enlight-L-123456`, the first service is
`/Enlight_L_123456/flexiv_joint_impedance_config_node/set_joint_impedance`.

Requires `rdk_control_mode:=joint_impedance`. The services are advertised either way, and explain
themselves rather than disappearing when the driver runs in `joint_position` mode.

| Property | Valid range | Unit |
| -------- | ----------- | ---- |
| Joint motion stiffness `K_q`     | `[0, RobotInfo::K_q_nom]`, per joint | Nm/rad |
| Joint motion damping ratio `Z_q` | `[0.3, 0.8]`, nominal 0.7 | –      |
| Maximum contact torque           | `[0, RobotInfo::tau_max]`, per joint | Nm     |
| Inertia shaping scale            | `[0.75, 1.0]`, nominal 1.0 | –     |

The bounds are per joint and differ per robot model, so read them from the topics rather than assuming:

```bash
NS=/Enlight_L_123456/flexiv_joint_impedance_config_node

ros2 topic echo $NS/joint_impedance --once

ros2 service call $NS/set_joint_impedance flexiv_msgs/srv/SetJointImpedance \
  "{k_q: [3000.0, 3000.0, 800.0, 800.0, 50.0, 25.0, 25.0]}"
```

Every request may name the joints it sets. Leave `joint_names` empty to address every covered
joint in the published order, or name a subset to change only those and leave the rest as they are:

```bash
ros2 service call $NS/set_joint_impedance flexiv_msgs/srv/SetJointImpedance \
  "{joint_names: [Enlight_L_123456_joint6, Enlight_L_123456_joint7], k_q: [15.0, 15.0]}"
```

A name that the interface does not cover, a joint named twice, or a value count that does not match
`joint_names` is rejected as a whole, and nothing changes. The response's `setting` always reports
every covered joint, so it shows the merged result rather than just what was sent.

### Dual-arm robots

A dual-arm Enlight/MICO is one RDK connection, so there is one set of services for the whole robot,
namespaced by the single `robot_sn`. `joint_names` is how one arm is set on its own — name that
arm's joints and the other arm is left untouched, both in what the driver holds and in what reaches
the robot:

```bash
NS=/Enlight_LL_123456/flexiv_joint_impedance_config_node

# Left arm only. The right arm keeps whatever it already had.
ros2 service call $NS/set_joint_impedance flexiv_msgs/srv/SetJointImpedance \
  "{joint_names: [left_Enlight_LL_123456_joint1, left_Enlight_LL_123456_joint2,
                  left_Enlight_LL_123456_joint3, left_Enlight_LL_123456_joint4,
                  left_Enlight_LL_123456_joint5, left_Enlight_LL_123456_joint6,
                  left_Enlight_LL_123456_joint7],
    k_q: [3000.0, 3000.0, 800.0, 800.0, 50.0, 25.0, 25.0]}"

# Both arms at once: leave joint_names empty and give 14 values, left joint1..7 then right joint1..7.
ros2 service call $NS/set_joint_impedance flexiv_msgs/srv/SetJointImpedance \
  "{k_q: [3000.0, 3000.0, 800.0, 800.0, 50.0, 25.0, 25.0,
          3000.0, 3000.0, 800.0, 800.0, 50.0, 25.0, 25.0]}"
```

The RDK sets a whole joint group at a time, so the driver merges the named joints into the values
it holds and sends only the joint groups the request actually touched: a left-arm request costs one
RDK call, not two. The one exception is the first delivery after a controller start, which carries
every group because nothing has reached the robot yet.

Notes:
- A stiffness of 0 makes that joint free-floating. This driver streams position commands, so such a joint will sag under gravity, the trajectory controller will accumulate tracking error, and the joint can drift into a soft limit and trigger a safety fault.
- A damping ratio away from the nominal 0.7 may lead to performance and stability issues.
- The robot resets these properties on every control mode entry, so the driver re-applies whatever
  was set on every controller start.
- The MICO-Plus and MICO-Ultra pan-tilt torso joints are not covered and cannot be named: the
  robot reports no nominal joint stiffness for them.

## Cartesian motion-force configuration

Interfaces and settings used by [`cartesian_motion_force_controller`](../flexiv_controllers/cartesian_motion_force_controller).

Each arm exports these interfaces under `<prefix>tcp`, with the same prefix as its joints, e.g.
`Enlight-L-123456_tcp`, or `left_Enlight-LL-123456_tcp` and `right_Enlight-LL-123456_tcp`:

| Interface | Type | Meaning |
| --------- | ---- | ------- |
| `cartesian_pose_{x,y,z,qw,qx,qy,qz}`     | command, state | TCP pose in world frame |
| `cartesian_wrench_{fx,fy,fz,mx,my,mz}`   | command | Target wrench in the force control frame, tracked on force-controlled axes only |
| `cartesian_velocity_{vx,vy,vz,wx,wy,wz}` | command | Target TCP velocity in world frame, 0 is the most robust |

The target wrench is the wrench sensed at the TCP, not the one it exerts: `f_z = +5 N` moves the
TCP along -Z of the force control frame until the sensed force is +5 N. With a `WORLD` force control
frame that is down. The force control frame is the TCP frame (`TCP_ONLINE`) unless set otherwise, so
set `WORLD` explicitly to push down along world Z.

Only the target pose and velocity are in the world frame. The target wrench, the Cartesian
impedance, the maximum contact wrench and the force-controlled axes with their velocity limit all
act along the axes of the force control frame.

The settings are services, one per RDK call, namespaced like the recovery interface. For
`Enlight-L-123456`, the first service is
`/Enlight_L_123456/flexiv_cartesian_motion_force_config_node/set_cartesian_impedance`.

| RDK call | Service | Valid range |
| -------- | ------- | ----------- |
| `SetCartesianImpedance()`  | `~/set_cartesian_impedance`     | `k_x` in `[0, RobotInfo::K_x_nom]`, empty means nominal; `z_x` in `[0.3, 0.8]`, nominal 0.7 |
| `SetMaxContactWrench()`    | `~/set_max_contact_wrench`      | `≥ 0`, infinity disables it |
| `SetNullSpacePosture()`    | `~/set_null_space_posture`      | `[RobotInfo::q_min, RobotInfo::q_max]`, one per arm joint in URDF order |
| `SetNullSpaceObjectives()` | `~/set_null_space_objectives`   | `[0, 1]`, `[0, 1]`, `[0.1, 1]` |
| `SetForceControlAxis()`    | `~/set_force_control_axis`      | `max_linear_vel` in `[0.005, 2.0]` m/s |
| `SetForceControlFrame()`   | `~/set_force_control_frame`     | `WORLD`, `TCP_ONLINE` (rotates with the TCP, the default) or `TCP_START` (TCP at the call, then fixed); only the orientation of `t_in_root` is used |
| `SetPassiveForceControl()` | `~/set_passive_force_control`   | – |
| Motion limits              | `~/set_cartesian_motion_limits` | `> 0`, defaults 0.5 m/s, 1.0 rad/s, 2.0 m/s², 5.0 rad/s²; non-real-time mode only |

For example, to force-control the Z axis:

```bash
ros2 service call /Enlight_L_123456/flexiv_cartesian_motion_force_config_node/set_force_control_axis flexiv_msgs/srv/SetForceControlAxis "{enabled_axes: [false, false, true, false, false, false]}"
```

Notes:
- The force/torque sensors are zeroed every time the controller starts, so nothing may be in contact with the robot then.
- A joint controller of an arm and the Cartesian controller cannot run at the same time; the torso controller can.
- The settings are only accepted while the controller runs, and every start begins from the robot's defaults, including the force control frame, which is reset to the TCP frame.
- The force control frame and passive force control are only accepted while no axis is force-controlled, i.e. before `set_force_control_axis`.
- The maximum contact wrench only limits motion-controlled axes.
- Moment control, i.e. force control of any of the rotational axes Rx, Ry and Rz, faults the robot unless force control is enabled for at most one of the linear axes X, Y and Z, no maximum contact moment is set, and the robot has a 6-axis F/T sensor at the flange (not needed on Enlight robots). `set_force_control_axis` refuses a request that breaks either of the first two, and warns about the sensor on other robots, since the driver cannot detect it.

### Dual-arm robots

Every per-arm array holds the left arm's (`ARM_1`) values first, e.g. 12 values for `max_wrench`,
and the null-space posture covers every arm joint in URDF order (14 values; the MICO torso joints
are not included). The torso of MICO-Plus/Ultra is not part of the Cartesian command: it holds
where it was, or follows `flexiv_torso_controller` if that keeps running, see
[Joint groups and controllers](#joint-groups-and-controllers).
