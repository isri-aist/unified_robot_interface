#pragma once

#include <robot_comm/Communication.h>
#include <robot_comm/CommunicationFactory.h>
#include <robot_controller/Controller.h>
#include <robot_interface/RobotParts.h>

#include <mc_rtc/Configuration.h>

#include <condition_variable>

namespace robot_manager
{

enum ControlMode
{
  POSITION = 0,
  VELOCITY,
  TORQUE
};

/// Manager-side proxy of one part (see GLOSSARY.md, Part): turns the part's
/// State messages into its robot's state, and its robot's command into the
/// part's Command messages, through the RobotParts set with setRobot(). Each
/// part is an interface of its own: own name and Zenoh key, own init
/// handshake, own delivered configuration. Subclass it for parts that need
/// custom behavior (see docs/RobotManager.md).
class RobotInterfaceBase
{
public:
  RobotInterfaceBase() = default;

  /// \param name Part name (PartConfig::name; for a flat entry, the robot's
  /// key under `Robots:`).
  /// \param config The part's settings (PartConfig::config).
  /// \param buffer_size Size of the state buffer.
  RobotInterfaceBase(std::string name, mc_rtc::Configuration config, uint8_t buffer_size)
  : name_(std::move(name)), config_(std::move(config)), dt_(config_("controller")("time_step")),
    buffer_size_(buffer_size) {};

  virtual ~RobotInterfaceBase() = default;
  RobotInterfaceBase(const RobotInterfaceBase &) = delete;
  RobotInterfaceBase & operator=(const RobotInterfaceBase &) = delete;
  RobotInterfaceBase(RobotInterfaceBase &&) = delete;
  RobotInterfaceBase & operator=(RobotInterfaceBase &&) = delete;

  virtual void init() = 0;
  virtual void reset() = 0;
  virtual void stop() = 0;

  /// Write the part's latest state into its robot (robot().setState()). The
  /// manager then passes the robot's merged state to `gc`
  /// (RobotParts::updateSensors()).
  virtual void updateSensors(robot_controller::Controller & gc) = 0;
  /// Send the part its share of its robot's command
  /// (robot().command(name(), mode, gc)), in the part's `controller.mode`.
  /// Sends nothing until the robot is initialized.
  virtual void updateControl(robot_controller::Controller & gc) = 0;

  /// True once every part of this robot has sent its first state. The
  /// controller does not run until every interface returns true. An override
  /// should still require robot().isInitialized().
  [[nodiscard]] virtual bool isInitialized() const
  {
    return robot_ != nullptr && robot_->isInitialized();
  }

  /// Why the connection to the part counts as lost, or empty while it is
  /// fine. The manager stops the controller as soon as one part reports an
  /// error, naming the part. Updated by updateSensors().
  [[nodiscard]] virtual std::string connectionError() const
  {
    return {};
  }

  /**
   * @brief Method in charge of robot sensors and commands update
   *
   */
  void controlThread(robot_controller::Controller & controller,
                     std::mutex & startM,
                     std::condition_variable & start_cv_,
                     bool & start) {
    // Not include `bool & running` like usual.
    // The value can be extract or change using methods defined in robot_controller::Controller
    // - isRunning()
    // - start()
    // - stop()
  };

  template<typename cm>
  void control();

  // TODO: use loadConfig instead of constructor to process
  void loadConfig(const mc_rtc::Configuration & config);

  /// Set the communication used to talk to the part's `uri interface`.
  void setCommunication(std::unique_ptr<robot_comm::Communication> communication)
  {
    communication_ = std::move(communication);
  }

  /// The robot this part belongs to. Set by the manager once, after
  /// construction and before the first updateSensors(); it outlives the
  /// interface.
  void setRobot(RobotParts & robot)
  {
    robot_ = &robot;
  }

  /// The robot this part belongs to (see setRobot()). Undefined before
  /// setRobot().
  [[nodiscard]] RobotParts & robot() const
  {
    return *robot_;
  }

  /// Part name: the interface's name and Zenoh key.
  [[nodiscard]] const std::string & name() const
  {
    return name_;
  }
  /// The part's settings (PartConfig::config), delivered by the init query.
  [[nodiscard]] const mc_rtc::Configuration & config() const
  {
    return config_;
  }
  /// The part's control period [s] (`controller.time_step`).
  [[nodiscard]] double dt() const
  {
    return dt_;
  }
  [[nodiscard]] uint8_t bufferSize() const
  {
    return buffer_size_;
  }

  /// Communication used to talk to the part's `uri interface`.
  [[nodiscard]] robot_comm::Communication & communication()
  {
    return *communication_;
  }

private:
  mutable std::mutex update_sensor_mtx_{};
  mutable std::mutex update_control_mtx_{};

  const std::string name_{};
  const mc_rtc::Configuration config_{};
  const double dt_{};
  const uint8_t buffer_size_{};

  std::vector<double> state_{};
  std::vector<double> command_{};

  std::unique_ptr<robot_comm::Communication> communication_{};

  RobotParts * robot_ = nullptr;

protected:
  ControlMode control_mode_ = POSITION;
};

} // namespace robot_manager
