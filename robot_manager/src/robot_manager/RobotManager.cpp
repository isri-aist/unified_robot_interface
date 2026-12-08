#include <robot_manager/RobotManager.h>

#include <robot_interface/DriverPathsConfig.h>

#include <mc_rbdyn/RobotLoader.h>

#include <fmt/core.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <spawn.h>
#include <stdexcept>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

extern char ** environ;

namespace robot_manager
{

namespace
{

std::filesystem::path selfExe()
{
  std::error_code ec;
  auto exe = std::filesystem::read_symlink("/proc/self/exe", ec);
  if(ec) return {};
  return exe;
}

void stopProcesses(const std::unordered_map<std::string, pid_t> & processes);

} // namespace

RobotManager::RobotManager() = default;

template<typename MakeController>
RobotManager::RobotManager(const mc_rtc::Configuration & config,
                           double timestep,
                           MakeController && make_controller,
                           const std::atomic<bool> & interrupt)
{
  // Own a copy: mc_rtc::Configuration copies share their data.
  config_.load(config);

  auto settings = readManagerConfig(config_, timestep);
  robot_configs_ = std::move(settings.robots);
  driver_paths_ = std::move(settings.driver_paths);
  fmt::print("{}\n", config_("Robots").dump(true, true));

  controller_ = std::forward<MakeController>(make_controller)(config_);
  if(!controller_)
  {
    throw std::invalid_argument("[RobotManager] No controller backend given");
  }

  // // Connect to the signal
  // auto & mc_controller = controller_->controller();
  // replace_slot_ = mc_controller.replaceRobot.connect(
  //     [&](const std::string & old_robot_name, const std::string & new_robot_name)
  //     {
  //       std::lock_guard<std::mutex> lock(replace_mutex_);
  //       replace_queue_.push({old_robot_name, new_robot_name});
  //       fmt::print("[mc_rtde] Signal caught: Request switching from {} to {}\n", old_robot_name,
  //       new_robot_name);
  //     });

  init(interrupt);
}

RobotManager::RobotManager(const std::string & mc_config_path, const std::atomic<bool> & interrupt)
: RobotManager(mc_control::MCGlobalController::GlobalConfiguration(mc_config_path), interrupt)
{
}

RobotManager::RobotManager(const mc_control::MCGlobalController::GlobalConfiguration & gconfig,
                           const std::atomic<bool> & interrupt)
: RobotManager(
      gconfig.config,
      gconfig.timestep,
      [this](const mc_rtc::Configuration & config)
      {
        const std::string backend = config("Controller", std::string{"mc_rtc"});
        return controller_loader_.create(backend, config.dump());
      },
      interrupt)
{
}

RobotManager::RobotManager(const mc_rtc::Configuration & config,
                           std::unique_ptr<robot_controller::Controller> controller,
                           const std::atomic<bool> & interrupt)
: RobotManager(
      config,
      config("Timestep", controller ? controller->timeStep() : 0.0),
      [&controller](const mc_rtc::Configuration &)
      {
        // Not from a plugin: destroy it with delete.
        return robot_controller::ControllerLoader::ControllerPtr(controller.release(),
                                                                 {[](robot_controller::Controller * c) { delete c; }});
      },
      interrupt)
{
}

RobotManager::~RobotManager()
{
  if(controller_) controller_->stop();

  cv_.notify_all();

  {
    std::lock_guard<std::mutex> lock(start_mutex_);
    start_control_ = true;
  }
  start_cv_.notify_all();

  if(main_thread_ && main_thread_->joinable())
  {
    main_thread_->join();
  }

  for(auto & t : threads_)
  {
    if(t.joinable())
    {
      t.join();
    }
  }

  stopSpawnedInterfaces();

  fmt::print("RobotManager shutdown complete.\n");
}

bool RobotManager::autostartEnabled(const mc_rtc::Configuration & part_config)
{
  return part_config.has("robot_interface") && part_config("robot_interface").has("autostart")
         && static_cast<bool>(part_config("robot_interface")("autostart"));
}

pid_t RobotManager::spawnRobotInterface(const std::string & part_name, const mc_rtc::Configuration & part_config)
{
  // posix_spawn below passes the parent environment, so the interface inherits URI_DRIVER_PATH.
  mc_rtc::Configuration iface_config;
  iface_config.add("name", part_name);
  iface_config.add("network_interface", part_config("network_interface"));
  iface_config.add("robot_interface", part_config("robot_interface"));
  iface_config.add("controller", part_config("controller"));
  if(!driver_paths_.empty())
  {
    iface_config.add("driver_paths", driver_paths_);
  }

  const auto config_path = std::filesystem::temp_directory_path() / ("robot_manager_" + part_name + "_interface.yaml");
  iface_config.save(config_path.string());

  auto bin_path = selfExe();
  if(bin_path.empty() || !std::filesystem::exists(bin_path))
  {
    bin_path = "uri"; // fall back to PATH lookup
  }

  fmt::print("[RobotManager] Spawning co-located robot_interface for part '{}': {} interface -c {} -n {}\n", part_name,
             bin_path.string(), config_path.string(), part_name);

  // posix_spawn (rather than fork()+exec()) avoids duplicating this process's
  // other threads (GUI server, ROS, ...) into the child: fork() in a
  // multi-threaded process only carries over the calling thread, so any lock
  // held by another thread at that instant is inherited pre-locked with no
  // owner left to release it. mlockall(MCL_FUTURE), active here since
  // main.cpp, makes plain fork() doubly unsafe (see fork(2)/mlockall(2)).
  const std::string bin_path_str = bin_path.string();
  const std::string config_path_str = config_path.string();
  std::array<char *, 7> argv{const_cast<char *>(bin_path_str.c_str()),
                             const_cast<char *>("interface"),
                             const_cast<char *>("-c"),
                             const_cast<char *>(config_path_str.c_str()),
                             const_cast<char *>("-n"),
                             const_cast<char *>(part_name.c_str()),
                             nullptr};

  pid_t pid = 0;
  int err = posix_spawnp(&pid, bin_path_str.c_str(), nullptr, nullptr, argv.data(), environ);
  if(err != 0)
  {
    fmt::print("[RobotManager][error] posix_spawn failed while spawning robot_interface for part '{}': {}\n", part_name,
               std::strerror(err));
    return -1;
  }

  spawned_interfaces_[part_name] = pid;
  return pid;
}

void RobotManager::stopSpawnedInterfaces()
{
  stopProcesses(spawned_interfaces_);
  spawned_interfaces_.clear();
}

namespace
{

/// SIGTERM each spawned robot_interface (part name -> pid), wait for it, and
/// SIGKILL it if it does not exit.
void stopProcesses(const std::unordered_map<std::string, pid_t> & processes)
{
  for(const auto & [part_name, pid] : processes)
  {
    if(pid <= 0)
    {
      continue;
    }

    fmt::print("[RobotManager] Stopping the robot_interface of part '{}' (pid {})\n", part_name, pid);

    if(::kill(pid, SIGTERM) != 0 && errno != ESRCH)
    {
      fmt::print(stderr,
                 "[RobotManager][warning] Failed to signal "
                 "the robot_interface of part '{}' (pid {}): {}\n",
                 part_name, pid, std::strerror(errno));
    }
  }

  for(const auto & [part_name, pid] : processes)
  {
    if(pid <= 0)
    {
      continue;
    }

    int status = 0;
    bool reaped = false;

    for(int i = 0; i < 50; ++i)
    {
      const pid_t result = ::waitpid(pid, &status, WNOHANG);

      if(result == pid)
      {
        reaped = true;
        break;
      }

      if(result < 0)
      {
        if(errno == EINTR)
        {
          continue;
        }

        if(errno == ECHILD)
        {
          reaped = true;
        }
        else
        {
          fmt::print(stderr,
                     "[RobotManager][warning] waitpid failed for "
                     "the robot_interface of part '{}' (pid {}): {}\n",
                     part_name, pid, std::strerror(errno));
        }

        break;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds{100});
    }

    if(reaped)
    {
      continue;
    }

    fmt::print(stderr,
               "[RobotManager][warning] The robot_interface of part '{}' "
               "(pid {}) did not exit after SIGTERM, sending SIGKILL\n",
               part_name, pid);

    if(::kill(pid, SIGKILL) != 0 && errno != ESRCH)
    {
      fmt::print(stderr,
                 "[RobotManager][warning] Failed to kill "
                 "the robot_interface of part '{}' (pid {}): {}\n",
                 part_name, pid, std::strerror(errno));
    }

    while(::waitpid(pid, &status, 0) < 0)
    {
      if(errno == EINTR)
      {
        continue;
      }

      if(errno != ECHILD)
      {
        fmt::print(stderr,
                   "[RobotManager][warning] Final waitpid failed for "
                   "the robot_interface of part '{}' (pid {}): {}\n",
                   part_name, pid, std::strerror(errno));
      }

      break;
    }
  }
}

} // namespace

void RobotManager::init(const std::atomic<bool> & interrupt)
{
  fmt::print("manager init start\n");

  mc_rtc::Configuration robots_config = config_("Robots");

  /* Start Zenoh Router if necessary */
  if(robots_config.dump().find("zenoh") != std::string::npos)
  {
    launchZenohRouter();
  }

  // "robot 'r'" for a flat robot (one part, named after it), "part 'p' of robot 'r'" otherwise.
  std::unordered_map<std::string, std::string> robot_of_part;
  const auto describePart = [&](const std::string & part) -> std::string
  {
    const auto robot = robot_of_part.find(part);
    if(robot == robot_of_part.end() || robot->second == part)
    {
      return fmt::format("robot '{}'", part);
    }
    return fmt::format("part '{}' of robot '{}'", part, robot->second);
  };

  // Parts that failed, while building their interface or at their init query.
  std::vector<std::string> failed_parts;
  // Robots with a failed part: their other parts are not init-queried.
  std::unordered_set<std::string> failed_robots;

  /* Map each robot's parts onto it, then set up one interface per part */
  for(const auto & robot_config : robot_configs_)
  {
    fmt::print("manager init robot {}\n", robot_config.name);
    auto & robot =
        *robots_.emplace(robot_config.name, std::make_unique<RobotParts>(robot_config, *controller_)).first->second;

    for(const auto & part : robot_config.parts)
    {
      robot_of_part.emplace(part.name, robot_config.name);
      if(interfaces_.count(part.name) != 0)
      {
        fmt::print("[RobotManager][error] Part '{}' already has an interface, skipping it\n", part.name);
        continue;
      }

      // The part's settings: what its interface is built from and delivers.
      mc_rtc::Configuration part_config = part.config;
      try
      {
        auto rm = mc_rbdyn::RobotLoader::get_robot_module(part.module());
        if(!rm->grippers().empty())
        {
          mc_rtc::Configuration grippers_config = part_config.add("grippers");
          for(const auto & gripper : rm->grippers())
          {
            grippers_config.add(gripper.name, gripper.joints);
          }
        }
      }
      catch(const std::exception & e)
      {
        fmt::print("[RobotManager][warning] Could not load module '{}' for part '{}' to check for grippers: {}\n",
                   part.module(), part.name, e.what());
      }

      if(autostartEnabled(part_config))
      {
        spawnRobotInterface(part.name, part_config);
      }

      std::unique_ptr<RobotInterfaceBase> interface = RobotInterfaceFactory::makeInterface(part.name, part_config);
      if(!interface)
      {
        fmt::print("[RobotManager][error] Could not create the interface of {} (interface type '{}') — skipping "
                   "robot '{}'.\n",
                   describePart(part.name), part_config("interface", std::string{"interface_template"}),
                   robot_config.name);
        failed_parts.push_back(part.name);
        failed_robots.insert(robot_config.name);
        continue;
      }
      interface->setRobot(robot);

      interfaces_.try_emplace(part.name, std::move(interface));
    }
  }

  /* Send init query to each robot_interface process (query/reply: waits for driver load confirmation). */
  // TODO: adding wait time like this might be a bad fix. Need a better robot-is-ready detection
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  for(auto & [part_name, interface] : interfaces_)
  {
    if(failed_robots.count(robot_of_part.at(part_name)) != 0)
    {
      continue; // Its robot is dropped anyway.
    }
    // Driver constructors may block for a while.
    constexpr auto init_query_timeout = std::chrono::seconds(60);
    const std::string init_topic = part_name + "/init";
    auto config_payload = interface->communication().serializer()->serialize(interface->config().dump());

    // The first reply may be lost while Zenoh discovers a freshly spawned peer.
    constexpr int max_attempts = 5;
    std::optional<robot_comm::ByteBuffer> reply;
    for(int attempt = 0; attempt < max_attempts && !reply; ++attempt)
    {
      if(attempt > 0)
      {
        fmt::print("[robot_manager] Retrying init query to the robot_interface of {} (attempt {}/{})…\n",
                   describePart(part_name), attempt + 1, max_attempts);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
      fmt::print("[robot_manager] Querying the robot_interface of {} (waiting up to {} s)…\n", describePart(part_name),
                 init_query_timeout.count());
      reply = interface->communication().query(init_topic, config_payload, init_query_timeout);
    }

    if(!reply)
    {
      fmt::print("[RobotManager][error] Init query to the robot_interface of {} timed out after {} attempts — is the "
                 "process running? Skipping its robot.\n",
                 describePart(part_name), max_attempts);
      failed_parts.push_back(part_name);
      continue;
    }

    const std::string reply_str(reply->begin(), reply->end());
    if(reply_str != "OK")
    {
      fmt::print("[RobotManager][error] Driver of {} failed to load: {} — skipping its robot.\n",
                 describePart(part_name), reply_str);
      failed_parts.push_back(part_name);
      continue;
    }

    fmt::print("[RobotManager] Driver of {} loaded successfully\n", describePart(part_name));
  }

  // A failed part fails its whole robot: drop the robot with all its parts,
  // and stop the parts' interfaces spawned here. Half a robot is never run.
  std::unordered_map<std::string, pid_t> dropped_processes;
  for(const auto & robot_config : robot_configs_)
  {
    const auto failed_part =
        std::find_if(robot_config.parts.begin(), robot_config.parts.end(), [&](const PartConfig & part)
                     { return std::find(failed_parts.begin(), failed_parts.end(), part.name) != failed_parts.end(); });
    if(failed_part == robot_config.parts.end())
    {
      continue;
    }
    if(robot_config.parts.size() > 1)
    {
      fmt::print("[RobotManager][error] Part '{}' of robot '{}' failed — skipping robot '{}' and all its parts.\n",
                 failed_part->name, robot_config.name, robot_config.name);
    }
    for(const auto & part : robot_config.parts)
    {
      interfaces_.erase(part.name);
      if(auto pid = spawned_interfaces_.find(part.name); pid != spawned_interfaces_.end())
      {
        dropped_processes.insert(*pid);
        spawned_interfaces_.erase(pid);
      }
    }
    // After its parts' interfaces, which point into it.
    robots_.erase(robot_config.name);
  }
  stopProcesses(dropped_processes);

  if(interfaces_.empty())
  {
    throw std::runtime_error(
        fmt::format("[RobotManager][error] No robot_interface responded — cannot start controller.\n"));
  }

  /* Check timestep compatifibility between mc_rtc and robot */
  double controller_s = controller_->timeStep();
  size_t max_step_size{0};
  for(auto & [part_name, interface] : interfaces_)
  {
    double cycle_s = interface->dt();
    auto cycle_ns = static_cast<size_t>(cycle_s * 1e9);
    auto controller_ns = static_cast<size_t>(controller_s * 1e9);
    if(controller_ns < cycle_ns)
    {
      throw std::runtime_error(fmt::format("[RobotManager][error] mc_rtc cannot run faster than the control "
                                           "frequency of {} (RobotTimeStep= {}s, Timestep={}s)\n",
                                           describePart(part_name), cycle_s, controller_s));
    }

    if(controller_ns % cycle_ns != 0)
    {
      throw std::runtime_error(fmt::format("[RobotManager][error] mc_rtc timestep must be a multiple of the control "
                                           "loop frequency of {} (RobotTimeStep= {}s, Timestep={}s)\n",
                                           describePart(part_name), cycle_s, controller_s));
    }

    size_t step_size = controller_ns / cycle_ns;
    size_t freq = std::ceil(1 / controller_s);
    size_t part_freq = std::ceil(1 / cycle_s);
    fmt::print("[RobotManager] mc_rtc running at {}Hz, part running at {}Hz\n", freq, part_freq);

    if(max_step_size < step_size)
    {
      max_step_size = step_size;
    }
  }

  fmt::print("[RobotManager] mc_rtc will compute commands every {} robot control step\n", max_step_size);

  /* Initialize all real robots */
  controller_->initializeRobots();

  /* Init threads */
  controller_->start();

  for(auto & [part_name, interface] : interfaces_)
  {
    auto * interface_ptr = interface.get();
    threads_.emplace_back([&, this, interface_ptr]()
                          { interface_ptr->controlThread(*controller_, start_mutex_, start_cv_, start_control_); });
  }

  main_thread_ = std::make_unique<std::thread>(&RobotManager::mainThread, this, max_step_size, std::ref(interrupt));

  fmt::print("manager init done\n");
}

void RobotManager::launchZenohRouter()
{
  if(zenoh_router_) return;

  // Installed with uri (robot_manager/etc/zenoh_router.json5), unless the config names another file
  const std::string zenoh_config_path =
      config_("ZenohRouter", mc_rtc::Configuration{})("configuration", std::string{URI_ZENOH_ROUTER_CONFIG});
  if(!std::filesystem::exists(zenoh_config_path))
  {
    throw std::runtime_error(fmt::format("[RobotManager] Zenoh router config not found: {}. Install uri, or set "
                                         "ZenohRouter: {{configuration: <file>}} in the manager config",
                                         zenoh_config_path));
  }
  zenoh::Config config = zenoh::Config::from_file(zenoh_config_path);
  fmt::print("[robot_manager] Launching Zenoh router from {}\n", zenoh_config_path);

  zenoh_router_ = std::make_unique<zenoh::Session>(zenoh::Session::open(std::move(config)));

  // Let the router fully start before clients try to connect
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
}

// TODO: move all configuration processing (defaults, validation, DriverPaths)
// out of RobotManager into its own class; Removing dependency on mc_rtc
ManagerConfig readManagerConfig(const mc_rtc::Configuration & config, double timestep)
{
  if(!config.has("Robots"))
  {
    throw std::runtime_error(
        fmt::format("No `Robots` section in the configuration, see etc/mc_rtc.yaml for an example\n"));
  }

  ManagerConfig result;
  result.driver_paths = robot_interface::driverPathsFromConfig(config, "DriverPaths", "mc_rtc configuration");
  result.robots = readRobots(config("Robots"), timestep);
  return result;
}

void RobotManager::mainThread(size_t step_size, const std::atomic<bool> & interrupt)
{
  size_t step = 0;

  double cycle_s = 0.005; // fallback: 200Hz
  if(!interfaces_.empty()) cycle_s = interfaces_.begin()->second->dt();

  using Clock = std::chrono::steady_clock;
  using Duration = std::chrono::duration<double>;
  auto next_wake = Clock::now();

  while(controller_->isRunning())
  {
    // Sleep until the next scheduled cycle tick.
    next_wake += std::chrono::duration_cast<Clock::duration>(Duration(cycle_s));
    std::this_thread::sleep_until(next_wake);

    if(interrupt)
    {
      controller_->stop();
      return;
    }

    // Each part writes its state into its robot, then each robot passes its
    // merged state on (and is initialized once every part has sent one).
    for(auto & [part_name, interface] : interfaces_) interface->updateSensors(*controller_);
    for(auto & [robot_name, robot] : robots_) robot->updateSensors(*controller_);

    // A lost part leaves the controller running on its robot's stale state:
    // stop. The other parts' interfaces hold their machine once commands stop.
    for(auto & [part_name, interface] : interfaces_)
    {
      if(const auto error = interface->connectionError(); !error.empty())
      {
        const auto & robot_name = interface->robot().name();
        const auto lost = part_name == robot_name ? fmt::format("robot '{}'", robot_name)
                                                  : fmt::format("part '{}' of robot '{}'", part_name, robot_name);
        fmt::print(stderr, "[RobotManager][error] Lost connection to {}: {}. Stopping the controller.\n", lost, error);
        controller_->stop();
        return;
      }
    }

    // Gate controller.run() until every interface has fed its initial sensor
    // values and called gc.init(), otherwise the Posture task would command
    // the robot from a default (potentially far) configuration.
    bool all_ready =
        std::all_of(interfaces_.begin(), interfaces_.end(), [](const auto & kv) { return kv.second->isInitialized(); });

    if(all_ready && step % step_size == 0) controller_->run();

    {
      std::lock_guard<std::mutex> lock(start_mutex_);
      start_control_ = true;
    }
    start_cv_.notify_all();

    for(auto & [part_name, interface] : interfaces_) interface->updateControl(*controller_);
    step++;
  }
}

} // namespace robot_manager
