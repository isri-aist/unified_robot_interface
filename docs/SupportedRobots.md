# Supported robots

URI talks to a robot through a **`RobotDriver` plugin**. Each plugin is a
standalone project in its own repository. This page lists the existing
drivers. To support a robot that is not listed, see
[Create a new robot driver](docNewRobotDriver.html).

## Drivers

| Driver | Robots | `robot_interface.driver` | SDK / transport | Commands | Repository |
|---|---|---|---|---|---|
| `rtde_driver` | Universal Robots (UR3e/UR5e/UR10e/...) | `RobotDriverRTDE` | [ur_client_library](https://github.com/UniversalRobots/Universal_Robots_Client_Library) (RTDE) | position, velocity, torque | [isri-aist/rtde_driver](https://github.com/isri-aist/rtde_driver) |
| `kortex_driver` | Kinova Gen3, Gen3 Lite | `RobotDriverKortex` | [Kortex API](https://github.com/Kinovarobotics/kortex) | position, velocity, torque | [isri-aist/kortex_driver](https://github.com/isri-aist/kortex_driver) |
| `xarm_driver` | UFACTORY xArm | `RobotDriverxArm` | xArm C++ SDK | position, velocity | [isri-aist/xarm_driver](https://github.com/isri-aist/xarm_driver) |
| `triorb_driver` | TriOrb omnidirectional mobile base | `RobotDriverTriOrb` | USB serial (`/dev/ttyACM0`) | position, velocity (planar) | [isri-aist/triorb_driver](https://github.com/isri-aist/triorb_driver) |
| `ros2_control_driver` | Any robot running a ros2_control `controller_manager` (UR, Franka, OpenArm, Gazebo/MuJoCo sims, ...) | `RobotDriverROS2Control` | ROS 2 topics | position, velocity, torque (depends on the active controllers) | [isri-aist/ros2_control_driver](https://github.com/isri-aist/ros2_control_driver) |
| fake driver (ships with URI) | Any robot or part, without hardware | `RobotDriverFake` | none | position, velocity (torque is recorded only) | this repository (`robot_interface/drivers/fake`) |
| `miroki_driver` | Enchanted Tools Mirokai | `RobotDriverMirokai` | ROS 2 topics (`enchanted_msgs`) | position, velocity, torque | [isri-aist/miroki_driver](https://github.com/isri-aist/miroki_driver) (private) |

"Commands" lists the `controller.mode` values the driver implements (see
[Robot manager](docRobotManager.html)). Asking for a mode the driver does not
support makes the driver throw or ignore the command.

To run a robot in simulation, see [Simulation](docSimulation.html).

## Robots with several parts

A robot made of several machines is one robot in the controller, loaded from
a RobotModule built by a robot module package, with one part per machine (see
[Robots with several parts](docRobotManager.html#robots-with-several-parts)).
Each part uses one of the drivers above.

| Robot | RobotModule (`module`) | Robot name | Parts | Robot module package |
|---|---|---|---|---|
| CallM: a UR5e on a TriOrb base | `CallM` | `callm` | `triorb` (`TriOrb`, `prefix: ""`, velocity), `ur5e` (`UR5e`, prefix `ur5e_`, position) | [isri-aist/mc_callm](https://github.com/isri-aist/mc_callm), which needs [mc_triorb](https://github.com/isri-aist/mc_triorb) and [mc_ur5e](https://github.com/isri-aist/mc_ur5e) |

### CallM

- Install `mc_callm` in the same prefix as mc_rtc. It registers `CallM`, the
  UR5e connected to the TriOrb's `mount` link. Controllers use
  `MainRobot: CallM` and see one robot `callm`, with no second robot and no
  contact constraint.
- The TriOrb's names are unchanged (`base_x`, `base_y`, `base_yaw`), the
  UR5e's carry the prefix `ur5e_` (`ur5e_shoulder_pan_joint`, `ur5e_tool0`).
  The `triorb` part therefore sets `prefix: ""` and the `ur5e` part keeps the
  default prefix. Renaming a part in `mc_rtc.yaml` alone fails the startup
  check that every joint has exactly one part.
- Example configurations, in `robot_manager/etc/`. The fake driver configs
  are given relative to the uri repository root, so run `uri manager` from
  there:

  | File | Base (`triorb`) | Arm (`ur5e`) |
  |---|---|---|
  | `mc_rtc_callm_robot.yaml` | `RobotDriverTriOrb` on `/dev/triorb` | `RobotDriverRTDE` |
  | `mc_rtc_callm_ursim.yaml` | `RobotDriverFake` (`fake_triorb.yaml`) | `RobotDriverRTDE` on URSim (`192.168.56.101`) |
  | `mc_rtc_callm_fake.yaml` | `RobotDriverFake` (`fake_triorb.yaml`) | `RobotDriverFake` (`fake_ur5e.yaml`) |

  `mc_rtc_callm.yaml` is the earlier setup, with `triorb` and `ur5e` as two
  separate robots.
- They enable `CallMController` (`triorb_driver/test_controllers/callm_controller`),
  which holds the starting posture and moves `base_yaw` and
  `ur5e_shoulder_pan_joint` along a sine, so both parts move.
- The base runs in velocity mode. Its command is the velocity of the planar
  joints `base_x`, `base_y`, `base_yaw`; whether the real TriOrb expects
  body-frame velocities is not settled yet.

## Messages

Every driver uses the same two messages, whatever the robot. `uri interface`
fills a `robot_comm::State` from the driver's getters each cycle. It passes
the `robot_comm::Command` it receives to `servoJ`, `speedJ` or `tauJ`,
according to `controller.mode`. The full definitions are in
[Communication](docCommunication.html).

| `State` field | Filled from | Drivers that provide it |
|---|---|---|
| `position` [rad] | `getActualQ()` | all |
| `velocity` [rad/s] | `getActualQd()` | all |
| `torque` [Nm] | `getJointTorques()` | all (`rtde_driver` reports the *target* torque) |
| `bodySensors` (IMU: orientation, angular velocity, linear acceleration) | `getIMUs()` | `miroki_driver` |
| `forceSensors` (F/T: force, torque, in sensor frame) | `getForceSensors()` | none yet |

| `Command` field | Sent to | Used when `controller.mode` is |
|---|---|---|
| `position` [rad] | `servoJ()` | `position` |
| `velocity` [rad/s] | `speedJ()` | `velocity` |
| `torque` [Nm] | `tauJ()` | `torque` |

Sensor data is matched by name to the RobotModule's body sensors and force
sensors. A driver that doesn't override `getIMUs()` or `getForceSensors()`
sends empty lists.

## Using a driver

Every driver is built and installed the same way. Use the **same install
prefix as URI**, because `uri interface` looks for plugins in
`<prefix>/lib/robot_interface`. To keep a driver elsewhere, list its directory in
the `URI_DRIVER_PATH` environment variable (see
[Robot interface](docRobotInterface.html#plugin-lookup)):

```bash
cmake -S . -B build \
  -DCMAKE_PREFIX_PATH=/path/to/install \
  -DCMAKE_INSTALL_PREFIX=/path/to/install
cmake --build build --parallel
cmake --install build
```

Then point a robot entry of `mc_rtc.yaml` at the driver's class name:

```yaml
Robots:
  ur5e:
    module: UR5e
    robot_interface:
      driver: RobotDriverRTDE
      ip: 192.168.1.100
```

Use `uri viewer -c <config>` to check that the plugin loads and reports joint
state before starting `uri manager`.

## Driver notes

### rtde_driver

- Runs the UR controller in headless mode: it sends the URScript program
  itself, so no URCap is needed. Set `UR_SCRIPT_FILE` if
  `external_control.urscript` is not found automatically.
- `sync()` blocks on each RTDE package, so the loop runs at the robot's RTDE
  rate (500 Hz by default).

### kortex_driver

- The Kortex API is downloaded by CMake if it is not found. Pass
  `-DKORTEX_ROOT_DIR=/opt/kortex` to use a local copy.
- Uses the robot's default username and password, which are hardcoded for now.

### xarm_driver

- Joint position control only (`set_mode(1)`, servo mode). `speedJ` and
  `tauJ` throw.

### triorb_driver

- `ip` is the serial device, e.g. `/dev/ttyACM0`.
- State is the planar pose `[x, y, theta]`. Commands are `[vx, vy, wz]` in
  velocity mode. In position mode, the driver turns the pose error into
  velocity commands; it does not use TriOrb's native position commands.
- Resets the odometry origin at startup. Has a watchdog and sends zero
  velocity on shutdown.

### ros2_control_driver

- A plain ROS 2 node, not a hardware plugin. It reads `/joint_states` and
  publishes to `forward_command_controller` topics. `controller_manager` must
  already be running with the right controllers active.
- Takes a YAML file through `robot_interface.config_path` that names the
  topics; `ip` and `port` are ignored. Supporting a new ros2_control robot
  only needs a new config file.
- Requires a sourced ROS 2 workspace at build and run time.

### miroki_driver

- Talks to Mirokai's own onboard controller through its ROS 2 bridge, one
  topic pair per body part. Needs the `enchanted_msgs` package from the
  Mirokai SDK.
- The robot must be in User Control Mode with joints enabled, otherwise
  commands are silently ignored.
- Takes the joint-group mapping (`etc/miroki.yaml`) through
  `robot_interface.config_path`.

### RobotDriverFake

- Ships with URI: it is built and installed into `<prefix>/lib/robot_interface`
  with `uri`, so it loads by name without a separate project. Use it to run a
  robot, or a part of one, end to end without hardware.
- `ip` and `port` are ignored. `robot_interface.config_path` is required and
  names a YAML file:

  ```yaml
  joints: 3                  # required: number of joints, > 0
  q0: [0.0, 0.5, -0.5]       # optional: starting positions [rad]; default all zeros
  period: 0.001              # optional: control period [s], > 0; default 0.001
  report_velocities: false   # optional: fill State.velocity; default false
  report_torques: false      # optional: fill State.torque; default false
  ```

- Reports `q0` until a command arrives. `servoJ` sets the positions,
  `speedJ` advances them by `velocity * period`, and `tauJ` only records the
  torques (the joints do not move). A command of the wrong size throws.
- `sync()` sleeps one `period` per call, so the loop runs at `1 / period`.
- Velocities and torques are reported only when the config asks for them:
  the velocity of the last command, and the last `tauJ` command.
- A missing or invalid config file fails `init` with an error naming the file.

## Compatibility

`uri interface` only loads plugins built against the current driver ABI
(`ROBOT_DRIVER_ABI_VERSION` in `RobotDriverTemplate.h`, currently 3). A
driver must use the current `create()` signature and call
`ROBOT_DRIVER_EXPORT_ABI_VERSION()`. Otherwise it is refused with
"built against an incompatible interface".

As of this writing, only `RobotDriverFake`, `rtde_driver` and `ros2_control_driver` do this.
`kortex_driver`, `xarm_driver` and `triorb_driver` still use the older
`create(name, ip, port)` signature. `miroki_driver` has the new signature but
does not export the ABI version. These drivers need that update before they
load with the current `uri`.
