#pragma once

#include <robot_comm/CommunicationFactory.h>
#include <robot_controller/ControllerLoader.h>
#include <robot_interface/RobotInterfaceFactory.h>
#include <robot_interface/RobotParts.h>

#include <mc_control/mc_global_controller.h>
#include <mc_rtc/SignalSlot.h>
#include <zenoh.hxx>

#include <sys/types.h>

#include <atomic>
#include <condition_variable>
#include <memory>
#include <queue>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace robot_manager
{

/// Run the manager returned by init() until the controller stops or
/// interrupt is set. `data` may also point to a RobotManager built in-process
/// (see RobotManager's constructor from a configuration and a backend).
void run(void * data, const std::atomic<bool> & interrupt);

/// The manager's settings, read from mc_rtc.yaml.
struct ManagerConfig
{
  /// The robots under `Robots:` and their parts.
  std::vector<RobotConfig> robots;
  /// Top-level `DriverPaths`.
  std::vector<std::string> driver_paths;
};

/// Read the manager's settings from `config`. `timestep` is the default
/// `controller.time_step` of each part. Throws if `config` is invalid.
ManagerConfig readManagerConfig(const mc_rtc::Configuration & config, double timestep);

/// Create a RobotManager from an mc_rtc.yaml file. Returns an owning pointer
/// to it.
void * init(const std::string & mc_config_path, uint64_t & cycle_ns, const std::atomic<bool> & interrupt);

/// Core of `uri manager`: runs the controller and one proxy per part.
///
/// Reads the `Robots:` section of mc_rtc.yaml into robots and their parts
/// (readRobots()), maps each part's joints onto its robot (RobotParts), starts
/// the co-located interfaces (`autostart`, per part), sends each part its init
/// query with its own settings, then exchanges states and commands with every
/// part. The controller backend sees whole robots only: each robot is
/// initialized once every one of its parts has sent a first state, and the
/// controller starts once every robot is initialized. A part that fails its
/// init query drops its whole robot. See docs/RobotManager.md.
class RobotManager
{
public:
  RobotManager();

  /// Load `mc_config_path` and initialize every robot. Returns once all
  /// robots are initialized or interrupt is set.
  ///
  /// The controller backend is the plugin named by `Controller:` (default
  /// "mc_rtc"), loaded through ControllerLoader. This is what `uri manager`
  /// uses.
  RobotManager(const std::string & mc_config_path, const std::atomic<bool> & interrupt);

  /// Build the manager from an already loaded configuration and an already
  /// constructed controller backend, then initialize every robot like the
  /// constructor above. This is the in-process seam used by tests (e.g. with a
  /// fake backend); `uri manager` keeps loading its backend by name.
  ///
  /// `config` has the shape of the manager's mc_rtc.yaml (`Robots:`,
  /// `Timestep:`, `DriverPaths:`, `ZenohRouter:`, ...) and is processed the
  /// same way; its `Controller:` key is ignored, since the backend is given.
  /// No configuration file is read from disk besides what `config` names
  /// (e.g. the Zenoh router configuration).
  ///
  /// The manager takes ownership of `controller` and destroys it after its
  /// threads have stopped; callers may keep a non-owning pointer to it while
  /// the manager is alive. Throws std::invalid_argument if `controller` is
  /// null, and the same errors as the constructor above for a bad
  /// configuration or when no robot answers its init query.
  ///
  /// Like the constructor above, this blocks until every robot interface has
  /// answered its init query, so the interfaces must already be running (or
  /// be started by `autostart`). On return the backend has been started and
  /// the control threads are running; drive it with run(), or wait for
  /// `controller().isRunning()` to turn false.
  RobotManager(const mc_rtc::Configuration & config,
               std::unique_ptr<robot_controller::Controller> controller,
               const std::atomic<bool> & interrupt);

  ~RobotManager();

  RobotManager(const RobotManager &) = delete;
  RobotManager & operator=(const RobotManager &) = delete;
  RobotManager(RobotManager &&) = delete;
  RobotManager & operator=(RobotManager &&) = delete;

  /// The controller backend.
  [[nodiscard]] robot_controller::Controller & controller()
  {
    return *controller_;
  }

  /// Part name -> manager-side proxy of that part. For a flat entry, the
  /// part name is the robot name.
  [[nodiscard]] const auto & interfaces()
  {
    return interfaces_;
  }

  /// Wake the main thread for the next control step.
  void notify()
  {
    cv_.notify_one();
  }

private:
  /// What both public constructors share: take `config` (mc_rtc.yaml-shaped,
  /// with `timestep` the global Timestep), read the robots and their parts
  /// from it (readManagerConfig()), create the backend from `config` with
  /// `make_controller`, then initialize every robot.
  template<typename MakeController>
  RobotManager(const mc_rtc::Configuration & config,
               double timestep,
               MakeController && make_controller,
               const std::atomic<bool> & interrupt);

  /// The configuration loaded from mc_rtc.yaml, with the backend plugin named
  /// by `Controller:`.
  RobotManager(const mc_control::MCGlobalController::GlobalConfiguration & gconfig,
               const std::atomic<bool> & interrupt);

  void init(const std::atomic<bool> & interrupt);

  robot_controller::ControllerLoader controller_loader_{};
  robot_controller::ControllerLoader::ControllerPtr controller_{};

  // TODO: make zenoh router optional
  void launchZenohRouter();
  std::unique_ptr<zenoh::Session> zenoh_router_;

  // Robots and their parts, read from `Robots:` by readManagerConfig().
  std::vector<RobotConfig> robot_configs_{};
  // Robot name -> its parts' mapping and merged state, built in init() from
  // robot_configs_ and the backend's robotJointNames() and
  // moduleJointNames(). Declared before interfaces_, whose robot() points
  // into it, so that it outlives them.
  std::unordered_map<std::string, std::unique_ptr<RobotParts>> robots_{};
  // Part name -> manager-side proxy of that part.
  std::unordered_map<std::string, std::unique_ptr<RobotInterfaceBase>> interfaces_{};

  /* Co-located robot_interface processes (robot_interface.autostart: true) */
  // Per part: `part_config` is PartConfig::config, `part_name` its name.
  static bool autostartEnabled(const mc_rtc::Configuration & part_config);
  pid_t spawnRobotInterface(const std::string & part_name, const mc_rtc::Configuration & part_config);
  void stopSpawnedInterfaces();
  std::unordered_map<std::string, pid_t> spawned_interfaces_{};
  // Top-level DriverPaths, written into each autostarted interface's config.
  std::vector<std::string> driver_paths_{};

  // The manager's mc_rtc.yaml configuration, as given.
  mc_rtc::Configuration config_;

  /* Start */
  // Start with main thread
  std::unique_ptr<std::thread> main_thread_;
  std::mutex start_mutex_;
  std::condition_variable start_cv_;
  bool start_control_{false};

  /* Multi-threading */
  std::condition_variable cv_;
  std::vector<std::thread> threads_;
  void mainThread(size_t step_size, const std::atomic<bool> & interrupt);

  /* Replace tools */
  struct ReplaceRequest
  {
    std::string old_robot_name;
    std::string new_robot_name;
  };
  mc_rtc::Slot<std::string, std::string> replace_slot_;
  std::queue<ReplaceRequest> replace_queue_;
  bool signal_received_ = false;
  mutable std::mutex replace_mutex_;

  // TODO idea here is to have a thread for each communication we are lauching for each robot
  // Would be nice to consider the case where robot are sharing the same timestep and protocol
  // Each thread is running at each robot dt.
  // Warning should be set in case the dt outreach protocol capacities
};

} // namespace robot_manager
