#pragma once

#include <robot_comm/serialization/Messages.h>
#include <robot_controller/Controller.h>

#include <mc_rtc/Configuration.h>

#include <cstddef>
#include <string>
#include <vector>

namespace robot_manager
{

/// One part of a robot, as read from the `Robots:` section (see GLOSSARY.md,
/// Part): one `uri interface` and its driver, feeding the robot's joints that
/// come from the part's own RobotModule.
struct PartConfig
{
  /// The part's name: its interface's name and Zenoh key, and the `-n` of its
  /// `uri interface`. Unique across the fleet. A flat entry's only part is
  /// named after its robot.
  std::string name;
  /// The part's settings, with the shape and the filled defaults of a flat
  /// `Robots:` entry today: `module`, `prefix`, `controller` (`mode`,
  /// `time_step`), `robot_interface` (`driver`, `ip`, `port`, ...),
  /// `network_interface` (`protocol`, ...), and `grippers`, `interface` when
  /// given. readRobots always sets `module` and `prefix`.
  /// This is what the part's manager-side interface is built from, what an
  /// autostarted interface is configured with, and what the init query
  /// delivers to the part's interface; it holds nothing of the robot's other
  /// parts. It is the only place the part's module and prefix are stored.
  mc_rtc::Configuration config;

  /// The part's own RobotModule, in which its driver's joint vectors are
  /// ordered: `config("module")`.
  ///
  /// Throws mc_rtc::Configuration::Exception when `config` has no `module`.
  std::string module() const;

  /// Prepended to every name from module() to get its name in the robot
  /// (ADR 0006): `config("prefix")`, which readRobots sets to the part's
  /// `prefix`, `<name>_` when not given, and `""` for the part of a flat
  /// entry (a `prefix` given in a flat entry is overwritten).
  ///
  /// Throws mc_rtc::Configuration::Exception when `config` has no `prefix`.
  std::string prefix() const;
};

/// One robot under `Robots:` (see GLOSSARY.md, Robot) and its parts.
struct RobotConfig
{
  /// The robot's key under `Robots:`, which is its name in the controller.
  std::string name;
  /// The robot's RobotModule (`module`).
  std::string module;
  /// The robot's parts, in the order they are listed under `parts:`. A flat
  /// entry has exactly one.
  std::vector<PartConfig> parts;
};

/// Read the `Robots:` section of the manager's configuration.
///
/// An entry with `parts:` is a robot made of the parts listed under it, a
/// map from part name to the part's settings:
///
///     Robots:
///       callm:
///         module: CallM
///         parts:
///           triorb: { module: triorb, prefix: "", robot_interface: {...} }
///           ur5e:   { module: UR5e, robot_interface: {...} }  # prefix ur5e_
///
/// An entry without `parts:` (flat, as before) is a robot with one part, named
/// after the robot, with the robot's module and an empty prefix, and the
/// entry itself as its settings. `base:` is applied to flat entries first, as
/// before.
///
/// For every part, `controller.mode` defaults to `position`,
/// `controller.time_step` to `timestep` and `network_interface.protocol` to
/// `zenoh/shm`; `module` and `robot_interface` with `driver`, `ip` and `port`
/// are required.
///
/// Throws std::runtime_error naming the robot (and the part) when a required
/// key is missing, when `base:` is used on a robot with `parts:` or inside a
/// part, or when two parts of the fleet share a name.
std::vector<RobotConfig> readRobots(const mc_rtc::Configuration & robots, double timestep);

/// A robot as the manager drives it: where each part's joints sit in the
/// robot, the robot's merged state, and the split of its command between its
/// parts (ADR 0005). The controller backend only ever sees the whole robot.
///
/// Built once at startup; every other member is called from the manager's
/// main thread only. Each part's manager-side interface (RobotInterfaceBase)
/// writes its part's states in with setState() and reads its part's command
/// with command(); the manager calls updateSensors() once per cycle, after
/// every part's interface has updated its sensors.
class RobotParts
{
public:
  /// Map each part's joints onto the robot.
  ///
  /// Asks `controller` for the robot's joint order
  /// (`jointNames(JointNamesOf::ROBOT, config.name)`) and for each part's
  /// module joint order (`jointNames(JointNamesOf::MODULE, part.module)`); the
  /// joint `j` of a part's module is the robot's joint `part.prefix + j`.
  ///
  /// Throws std::runtime_error, naming the robot and, where it applies, the
  /// part and the joint, when: the controller has no such robot; a joint of
  /// the robot belongs to no part; a joint belongs to two parts; a joint of a
  /// part's module is not a joint of the robot.
  RobotParts(const RobotConfig & config, const robot_controller::Controller & controller);

  /// The robot's name in the controller.
  [[nodiscard]] const std::string & name() const;

  /// The names of the robot's parts, in configuration order.
  [[nodiscard]] std::vector<std::string> partNames() const;

  /// `part`'s prefix in this robot. Throws std::out_of_range for an unknown
  /// part.
  [[nodiscard]] const std::string & prefix(const std::string & part) const;

  /// Record `part`'s latest state, in its module's joint order.
  ///
  /// Its positions are written into the robot's joints the part owns. Its
  /// velocities and torques (each may be empty: not reported) are kept for
  /// updateSensors(). Its force sensor and IMU names get the part's prefix.
  ///
  /// Throws std::runtime_error naming the part when a non-empty position,
  /// velocity or torque vector does not have one value per joint of the
  /// part's module, and std::out_of_range for an unknown part.
  void setState(const std::string & part, const robot_comm::State & state);

  /// Whether every part has sent a state with positions, so that the robot
  /// has been (or, at the next updateSensors(), will be) initialized.
  [[nodiscard]] bool hasEveryPart() const;

  /// True once updateSensors() has initialized the robot in the controller.
  [[nodiscard]] bool isInitialized() const;

  /// Pass the robot's merged state to `gc`, under the robot's name, in the
  /// robot's joint order. Does nothing until every part has sent a state.
  ///
  /// The first time every part has sent a state, calls
  /// `gc.initializeRobot(name(), q)` with the merged positions. On every call
  /// from then on: `setEncoderValues` with the merged positions;
  /// `setEncoderVelocities` only if every part's latest state has
  /// velocities, and `setJointTorques` only if every part's latest state has
  /// torques (otherwise they are not called at all); `setBodySensor` and
  /// `setForceSensor` for each sensor of the parts' latest states, under the
  /// prefixed names.
  void updateSensors(robot_controller::Controller & gc);

  /// The robot's command in `mode`, read from `gc.command(name(), mode)`,
  /// restricted to `part`'s joints and in its module's joint order. Empty
  /// when the controller's command is empty.
  ///
  /// Throws std::out_of_range for an unknown part, and std::runtime_error
  /// naming the robot when a non-empty command does not have one value per
  /// joint of the robot.
  [[nodiscard]] std::vector<double> command(const std::string & part,
                                            robot_controller::ControlMode mode,
                                            const robot_controller::Controller & gc) const;

private:
  /// One part: where its module's joints sit in the robot, and its latest
  /// state.
  struct Part
  {
    std::string name;
    std::string prefix;
    /// robot_indices[i]: the robot's joint index of the part module's joint i.
    std::vector<size_t> robot_indices;
    /// Latest state, its sensor names already prefixed.
    robot_comm::State state;
    /// Whether a state with positions has been received.
    bool has_state = false;
  };

  std::string name_;
  std::vector<Part> parts_;
  /// Merged positions, in the robot's joint order.
  std::vector<double> q_;
  bool initialized_ = false;
};

} // namespace robot_manager
