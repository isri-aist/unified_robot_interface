#pragma once

#include <robot_interface/RobotDriverTemplate.h>
#include <robot_interface/driver/GripperInfo.h>
#include <robot_interface/driver/api.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace robot_interface
{

/// Driver for a robot that does not exist: it lets a robot, or a part of one,
/// run end to end without hardware. Its plugin name, and the
/// `robot_interface.driver` value that selects it, is `RobotDriverFake`. It is
/// built and installed with URI into `<prefix>/lib/robot_interface/`.
///
/// ## Configuration
///
/// `ip` and `port` are ignored. `config_path` (`robot_interface.config_path`)
/// is required and names a YAML file:
///
/// ```yaml
/// joints: 3                  # required: number of joints, > 0
/// q0: [0.0, 0.5, -0.5]       # optional: starting positions [rad], `joints`
///                            #   values; defaults to all zeros
/// period: 0.001              # optional: control period [s], > 0; default 0.001
/// report_velocities: false   # optional: getActualQd() non-empty; default false
/// report_torques: false      # optional: getJointTorques() non-empty; default false
/// ```
///
/// The constructor throws `std::runtime_error`, with the file's path and the
/// reason in its message, when `config_path` is empty, the file is missing or
/// is not valid YAML, `joints` is missing or not positive, `q0` does not have
/// `joints` values, or `period` is not positive.
///
/// ## Behaviour
///
/// - getActualQ() returns `q0` until a command arrives, then the current
///   positions.
/// - servoJ(q) sets the current positions to `q`.
/// - speedJ(qd) advances the current positions by `qd * period`.
/// - tauJ(tau) does not move the joints; it only records `tau`.
/// - Commands take effect at once: the next getActualQ() reflects them.
/// - A command whose size is not `joints` throws `std::invalid_argument` and
///   changes nothing.
/// - sync() sleeps until the next multiple of `period` since the previous
///   sync(), so it paces the control loop as a real robot would.
/// - getActualQd() returns `{}` unless `report_velocities` is true. Then it
///   returns the velocity of the last command: `qd` after speedJ, the
///   position change divided by `period` after servoJ, zeros after tauJ or
///   before any command.
/// - getJointTorques() returns `{}` unless `report_torques` is true. Then it
///   returns the last tauJ() command, or zeros before any.
/// - No IMUs or force sensors; stop() does nothing.
class RobotDriverFake : public RobotDriver
{
public:
  /// Reads and checks the configuration file at `config_path` (see above).
  /// Throws std::runtime_error if it is missing or invalid.
  explicit RobotDriverFake(const std::string & config_path);

  ~RobotDriverFake() override = default;

  void sync() override;
  std::vector<double> getActualQ() override;
  std::vector<double> getActualQd() override;
  std::vector<double> getJointTorques() override;
  void servoJ(const std::vector<double> & q) override;
  void speedJ(const std::vector<double> & alpha) override;
  void tauJ(const std::vector<double> & tau) override;

private:
  std::vector<double> q_;
  std::vector<double> qd_;
  std::vector<double> tau_;
  double period_ = 0.001;
  bool report_velocities_ = false;
  bool report_torques_ = false;
  std::chrono::steady_clock::time_point next_tick_;
};

} // namespace robot_interface

// ── robot_interface plugin symbols ────────────────────────────────────────────
// ROBOT_DRIVER_PLUGIN registers "RobotDriverFake". create() ignores `name`,
// `ip`, `port` and `grippers`, and forwards `config_path` to the constructor.
extern "C"
{
  ROBOT_DRIVER_DLLAPI void ROBOT_DRIVER_PLUGIN(std::vector<std::string> & classes);

  ROBOT_DRIVER_DLLAPI robot_interface::RobotDriver * create(const std::string & name,
                                                            const std::string & ip,
                                                            const uint16_t & port,
                                                            const std::string & config_path,
                                                            const std::vector<robot_interface::GripperInfo> & grippers);

  ROBOT_DRIVER_DLLAPI void destroy(robot_interface::RobotDriver * ptr);
}
