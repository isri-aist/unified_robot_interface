#pragma once

#include <array>
#include <string>
#include <vector>

namespace robot_controller
{

/// Type of command a robot receives (`controller.mode`).
enum class ControlMode
{
  POSITION,
  VELOCITY,
  TORQUE
};

/// Whose joint names `Controller::jointNames` returns.
enum class JointNamesOf
{
  /// A robot the controller has, looked up by its name in the controller
  /// (its name under `Robots:`, e.g. `callm`). The answer is that robot's
  /// reference joint order.
  ROBOT,
  /// A RobotModule, looked up by its module name (e.g. `JVRC1`, `UR5e`),
  /// whether or not the controller has a robot built from it. The module is
  /// loaded if needed; the answer is the module's own reference joint order,
  /// with its unprefixed joint names.
  MODULE
};

/// Control framework run by `uri manager`, loaded as a backend plugin.
///
/// Implement it to support a controller other than mc_rtc (see
/// docs/RobotManager.md, "Controller backend"). Robots are identified by
/// their name under `Robots:`, and joint vectors follow each robot's
/// reference joint order.
class Controller
{
public:
  virtual ~Controller() = default;

  /// Run one control step.
  virtual void run() = 0;
  /// Whether the controller is running.
  virtual bool isRunning() const = 0;
  /// Start running.
  virtual void start() = 0;
  /// Stop running.
  virtual void stop() = 0;

  /// Control period [s].
  virtual double timeStep() const = 0;

  /// Set the measured joint positions [rad] of `robot`.
  virtual void setEncoderValues(const std::string & robot, const std::vector<double> & values) = 0;

  /// Set the measured joint velocities [rad/s] of `robot`.
  virtual void setEncoderVelocities(const std::string & robot, const std::vector<double> & values) = 0;

  /// Set the measured joint torques [Nm] of `robot`.
  virtual void setJointTorques(const std::string & robot, const std::vector<double> & values) = 0;

  /// Initialize `robotName` from its first joint positions [rad]. Called once
  /// per robot, when its first state arrives.
  virtual void initializeRobot(const std::string & robotName, const std::vector<double> & encoderValues) = 0;

  /// Called once after all robots are known, before the control loop starts.
  virtual void initializeRobots() = 0;

  /// Set an IMU reading of `robot`: orientation quaternion (w, x, y, z),
  /// angular velocity [rad/s] and linear acceleration [m/s²].
  virtual void setBodySensor(const std::string & robot,
                             const std::string & sensorName,
                             const std::array<double, 4> & orientation,
                             const std::array<double, 3> & angularVelocity,
                             const std::array<double, 3> & linearAcceleration) = 0;

  /// Set a force/torque reading of `robot`, in the sensor frame: force [N]
  /// and torque [Nm].
  virtual void setForceSensor(const std::string & robot,
                              const std::string & sensorName,
                              const std::array<double, 3> & force,
                              const std::array<double, 3> & torque) = 0;

  /// Latest command for `robot` in the given mode.
  virtual std::vector<double> command(const std::string & robot, ControlMode mode) const = 0;

  /// Joint names, in reference joint order, of a robot or of a RobotModule.
  ///
  /// - `JointNamesOf::ROBOT`: `name` is a robot of the controller. Returns
  ///   the robot's reference joint order, the order of every joint vector
  ///   exchanged with the controller for that robot (`setEncoderValues`,
  ///   `command`, ...). For a robot with several parts these are the joints
  ///   of the whole robot, each part's joints carrying that part's prefix
  ///   (ADR 0006). mc_rtc: `mc_rbdyn::Robot::refJointOrder()`.
  /// - `JointNamesOf::MODULE`: `name` is a RobotModule name. Returns the
  ///   module's reference joint order, the order a part's driver uses for its
  ///   joints, without any prefix. mc_rtc:
  ///   `mc_rbdyn::RobotModule::ref_joint_order()` of the module loaded through
  ///   `mc_rbdyn::RobotLoader`.
  ///
  /// `uri manager` calls it once per robot and once per part at startup,
  /// before the control loop, to map each part's joints onto its robot's
  /// joints and to check that every joint of the robot has exactly one part
  /// (ADR 0005). It is not called in the real-time loop.
  ///
  /// Throws `std::invalid_argument` if the controller has no robot named
  /// `name` (`ROBOT`), or no RobotModule named `name` can be loaded
  /// (`MODULE`). The message names it: `Unknown robot 'callm'` or
  /// `Unknown robot module 'CallM'`. A module name is never resolved as a
  /// robot name, and the other way round.
  virtual std::vector<std::string> jointNames(JointNamesOf of, const std::string & name) const = 0;
};

} // namespace robot_controller
