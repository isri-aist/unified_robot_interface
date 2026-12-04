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

  /// Joint names of the robot named `robot` in the controller (its key under
  /// `Robots:`, e.g. `callm`), in the robot's reference joint order: the
  /// order of every joint vector exchanged with the controller for that robot
  /// (`setEncoderValues`, `command`, ...). For a robot with several parts
  /// these are the joints of the whole robot, each part's joints carrying
  /// that part's prefix (ADR 0006): `base_x`, ..., `ur5e_shoulder_pan_joint`.
  /// mc_rtc: `mc_rbdyn::Robot::refJointOrder()`.
  ///
  /// `uri manager` calls it once per robot at startup, before the control
  /// loop, to map the robot's parts onto it (ADR 0005). It is not called in
  /// the real-time loop.
  ///
  /// Throws `std::invalid_argument("Unknown robot '<robot>'")` if the
  /// controller has no robot with that name. A RobotModule name is not a
  /// robot name: `robotJointNames("CallM")` throws even when the robot
  /// `callm` is built from the module `CallM`.
  virtual std::vector<std::string> robotJointNames(const std::string & robot) const = 0;

  /// Joint names of the RobotModule named `module` (e.g. `UR5e`, `JVRC1`), in
  /// the module's own reference joint order, without any prefix: the order a
  /// part's driver uses for its joints (`shoulder_pan_joint`, ...). Works
  /// whether or not the controller has a robot built from that module; the
  /// module is loaded if needed. mc_rtc:
  /// `mc_rbdyn::RobotModule::ref_joint_order()` of the module loaded through
  /// `mc_rbdyn::RobotLoader`.
  ///
  /// `uri manager` calls it once per part at startup, before the control
  /// loop, to map the part's joints onto its robot's joints and to check that
  /// every joint of the robot has exactly one part (ADR 0005). It is not
  /// called in the real-time loop.
  ///
  /// Throws `std::invalid_argument("Unknown robot module '<module>'")` if no
  /// RobotModule with that name can be loaded. A robot name is not a module
  /// name: `moduleJointNames("callm")` throws.
  virtual std::vector<std::string> moduleJointNames(const std::string & module) const = 0;
};

} // namespace robot_controller
