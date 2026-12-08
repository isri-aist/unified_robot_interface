#pragma once

#include <robot_comm/serialization/Messages.h>
#include <robot_controller/Controller.h>

#include <mc_rtc/Configuration.h>

#include <cstddef>
#include <string>
#include <vector>

namespace robot_manager
{

/// One part of a robot: one `uri interface` and its driver.
struct PartConfig
{
  /// The part's name, also its interface's name. A flat entry's only part is
  /// named after its robot.
  std::string name;
  /// The part's configuration entry, with defaults filled. Always has
  /// `module` and `prefix`.
  mc_rtc::Configuration config;

  /// The part's RobotModule.
  std::string module() const;

  /// Prepended to the module's joint names to get their names in the robot.
  std::string prefix() const;
};

/// One robot under `Robots:` and its parts.
struct RobotConfig
{
  /// The robot's key under `Robots:`.
  std::string name;
  /// The robot's RobotModule.
  std::string module;
  /// The robot's parts. A flat entry has exactly one.
  std::vector<PartConfig> parts;
};

/// Read the `Robots:` section of the manager's configuration.
///
/// An entry with `parts:` is a robot made of those parts:
///
///     Robots:
///       callm:
///         module: CallM
///         parts:
///           triorb: { module: triorb, prefix: "", robot_interface: {...} }
///           ur5e:   { module: UR5e, robot_interface: {...} }  # prefix ur5e_
///
/// An entry without `parts:` (flat) is a robot with one part, named after the
/// robot, with an empty prefix.
///
/// Throws std::runtime_error when the configuration is invalid.
std::vector<RobotConfig> readRobots(const mc_rtc::Configuration & robots, double timestep);

/// A robot as the manager drives it: maps each part's joints onto the robot,
/// merges the parts' states, and splits the robot's command between them.
class RobotParts
{
public:
  /// Map each part's joints onto the robot. Throws std::runtime_error if a
  /// robot joint belongs to no part or to two parts, or a part joint is not
  /// in the robot.
  RobotParts(const RobotConfig & config, const robot_controller::Controller & controller);

  /// The robot's name in the controller.
  [[nodiscard]] const std::string & name() const;

  /// The names of the robot's parts.
  [[nodiscard]] std::vector<std::string> partNames() const;

  /// `part`'s prefix.
  [[nodiscard]] const std::string & prefix(const std::string & part) const;

  /// Record `part`'s latest state, in its module's joint order.
  void setState(const std::string & part, const robot_comm::State & state);

  /// Whether every part has sent a state with positions.
  [[nodiscard]] bool hasEveryPart() const;

  /// True once updateSensors() has initialized the robot in the controller.
  [[nodiscard]] bool isInitialized() const;

  /// Pass the robot's merged state to `gc`. Initializes the robot the first
  /// time every part has sent a state. Velocities and torques are passed only
  /// if every part reports them.
  void updateSensors(robot_controller::Controller & gc);

  /// `part`'s share of the robot's command in `mode`, in its module's joint
  /// order.
  [[nodiscard]] std::vector<double> command(const std::string & part,
                                            robot_controller::ControlMode mode,
                                            const robot_controller::Controller & gc) const;

private:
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
