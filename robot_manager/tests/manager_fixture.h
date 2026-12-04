#pragma once

// In-process rig for testing the whole manager: a fake controller backend
// (scripted commands, recorded states), and one in-process RobotInterface per
// robot running a fake driver that records what it is commanded. Everything
// talks over Zenoh, with topic names unique to the running test, through a
// Zenoh router of the rig's own on a Unix socket unique to the process and the
// rig: no multicast scouting and no shared memory, so tests running at the
// same time in other processes neither meet nor share anything.
//
//   ManagerRig rig;
//   const auto arm = rig.addRobot("arm", {.mode = "position"});
//   rig.controller().setCommand(arm, ControlMode::POSITION, {1.0, 2.0, 3.0});
//   rig.startManager();
//   EXPECT_TRUE(waitFor([&] { return rig.probe(arm).received("servoJ", {1.0, 2.0, 3.0}); }));
//
// A robot with several parts: one in-process interface (and fake driver) per
// part, keyed by the part's full name. The backend answers robotJointNames()
// and moduleJointNames() from tables set with
// FakeController::setRobotJointNames() and setModuleJointNames():
//
//   const auto base = rig.partName("base");
//   const auto arm = rig.partName("arm");
//   rig.controller().setModuleJointNames("Base", {"x", "y"});
//   rig.controller().setModuleJointNames("Arm", {"a"});
//   PartOptions base_options;
//   base_options.module = "Base";
//   base_options.prefix = "";
//   PartOptions arm_options;
//   arm_options.module = "Arm";
//   const auto robot = rig.addRobotWithParts("callm", "CallM", {{"base", base_options}, {"arm", arm_options}});
//   rig.controller().setRobotJointNames(robot, {"x", "y", arm + "_a"});

#include <robot_comm/CommunicationFactory.h>
#include <robot_controller/Controller.h>
#include <robot_interface/RobotDriverTemplate.h>
#include <robot_interface/RobotInterface.h>
#include <robot_manager/RobotManager.h>

#include <mc_rtc/Configuration.h>

#include <gtest/gtest.h>
#include <unistd.h>
#include <zenoh.hxx>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace manager_test
{

using namespace std::chrono_literals;
using Joints = std::vector<double>;
using robot_controller::ControlMode;
using Names = std::vector<std::string>;

/// Poll `condition` until it holds or `timeout` expires.
inline bool waitFor(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 5s)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while(std::chrono::steady_clock::now() < deadline)
  {
    if(condition()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return condition();
}

/// `n` written with the letters a-p (base 16), for file names that must not
/// contain digits: the configuration delivered to a part carries the path of
/// its session's Zenoh configuration, and tests search it for numbers.
inline std::string lettersOf(unsigned long n)
{
  std::string letters;
  do
  {
    letters.insert(letters.begin(), static_cast<char>('a' + n % 16));
    n /= 16;
  } while(n != 0);
  return letters;
}

/// Name of the running test, usable in topic names.
inline std::string currentTestName()
{
  const auto * info = testing::UnitTest::GetInstance()->current_test_info();
  std::string name = std::string{info->test_suite_name()} + "_" + info->name();
  std::replace_if(name.begin(), name.end(), [](char c) { return !std::isalnum(static_cast<unsigned char>(c)); }, '_');
  return name;
}

// ─── Fake controller backend ─────────────────────────────────────────────────

/// One state call the manager made on the backend.
struct StateCall
{
  /// "setEncoderValues", "setEncoderVelocities", "setJointTorques",
  /// "initializeRobot", "setBodySensor" or "setForceSensor".
  std::string kind;
  std::string robot;
  /// Joint values, or the sensor reading flattened.
  Joints values;
  /// Sensor name, for the sensor calls.
  std::string sensor{};
};

/// Thread-safe controller backend: the manager calls it from its main thread
/// and from one thread per robot.
class FakeController : public robot_controller::Controller
{
public:
  explicit FakeController(double time_step = 0.005) : time_step_(time_step)
  {
    // The module of the flat robots added by ManagerRig::addRobot() by default:
    // the default FakeDriver state has three joints.
    setModuleJointNames("env/ground", {"joint_1", "joint_2", "joint_3"});
  }

  /// Answer robotJointNames(`robot`) with `joints` from now on. Robots not set
  /// throw std::invalid_argument, as the real backend does.
  void setRobotJointNames(const std::string & robot, Names joints)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    robot_joint_names_[robot] = std::move(joints);
  }

  /// Answer moduleJointNames(`module`) with `joints` from now on. Modules not
  /// set throw std::invalid_argument, as the real backend does.
  void setModuleJointNames(const std::string & module, Names joints)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    module_joint_names_[module] = std::move(joints);
  }

  /// The joint names set for the robot `robot`, if any.
  std::optional<Names> robotJointNamesSet(const std::string & robot) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return find(robot_joint_names_, robot);
  }

  /// The joint names set for the module `module`, if any.
  std::optional<Names> moduleJointNamesSet(const std::string & module) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return find(module_joint_names_, module);
  }

  /// Command returned for `robot` in `mode` from now on (empty by default).
  void setCommand(const std::string & robot, ControlMode mode, Joints values)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    commands_[{robot, mode}] = std::move(values);
  }

  /// Every state call so far, in order.
  std::vector<StateCall> stateCalls() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_calls_;
  }

  /// Values of the latest `kind` call for `robot` on sensor `sensor`, if any.
  std::optional<Joints> lastSensor(const std::string & kind,
                                   const std::string & robot,
                                   const std::string & sensor) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for(auto it = state_calls_.rbegin(); it != state_calls_.rend(); ++it)
    {
      if(it->kind == kind && it->robot == robot && it->sensor == sensor) return it->values;
    }
    return std::nullopt;
  }

  /// Values of the latest `kind` call for `robot`, if any.
  std::optional<Joints> last(const std::string & kind, const std::string & robot) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for(auto it = state_calls_.rbegin(); it != state_calls_.rend(); ++it)
    {
      if(it->kind == kind && it->robot == robot) return it->values;
    }
    return std::nullopt;
  }

  /// Number of `kind` calls for `robot`.
  long count(const std::string & kind, const std::string & robot) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::count_if(state_calls_.begin(), state_calls_.end(),
                         [&](const StateCall & c) { return c.kind == kind && c.robot == robot; });
  }

  /// Robots whose command was asked for, with the mode, in order.
  std::vector<std::pair<std::string, ControlMode>> commandQueries() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return command_queries_;
  }

  std::atomic<int> runs{0};
  std::atomic<int> starts{0};
  std::atomic<int> stops{0};
  std::atomic<int> initialize_robots_calls{0};

  // robot_controller::Controller

  void run() override
  {
    ++runs;
  }

  bool isRunning() const override
  {
    return running_;
  }

  void start() override
  {
    ++starts;
    running_ = true;
  }

  void stop() override
  {
    ++stops;
    running_ = false;
  }

  double timeStep() const override
  {
    return time_step_;
  }

  void setEncoderValues(const std::string & robot, const std::vector<double> & values) override
  {
    record({"setEncoderValues", robot, values});
  }

  void setEncoderVelocities(const std::string & robot, const std::vector<double> & values) override
  {
    record({"setEncoderVelocities", robot, values});
  }

  void setJointTorques(const std::string & robot, const std::vector<double> & values) override
  {
    record({"setJointTorques", robot, values});
  }

  void initializeRobot(const std::string & robot, const std::vector<double> & values) override
  {
    record({"initializeRobot", robot, values});
  }

  void initializeRobots() override
  {
    ++initialize_robots_calls;
  }

  void setBodySensor(const std::string & robot,
                     const std::string & sensor,
                     const std::array<double, 4> & orientation,
                     const std::array<double, 3> & angular_velocity,
                     const std::array<double, 3> & linear_acceleration) override
  {
    Joints values(orientation.begin(), orientation.end());
    values.insert(values.end(), angular_velocity.begin(), angular_velocity.end());
    values.insert(values.end(), linear_acceleration.begin(), linear_acceleration.end());
    record({"setBodySensor", robot, values, sensor});
  }

  void setForceSensor(const std::string & robot,
                      const std::string & sensor,
                      const std::array<double, 3> & force,
                      const std::array<double, 3> & torque) override
  {
    Joints values(force.begin(), force.end());
    values.insert(values.end(), torque.begin(), torque.end());
    record({"setForceSensor", robot, values, sensor});
  }

  std::vector<double> command(const std::string & robot, ControlMode mode) const override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    command_queries_.emplace_back(robot, mode);
    const auto it = commands_.find({robot, mode});
    return it == commands_.end() ? Joints{} : it->second;
  }

  std::vector<std::string> robotJointNames(const std::string & robot) const override
  {
    if(auto joints = robotJointNamesSet(robot)) return *joints;
    throw std::invalid_argument("Unknown robot '" + robot + "'");
  }

  std::vector<std::string> moduleJointNames(const std::string & module) const override
  {
    if(auto joints = moduleJointNamesSet(module)) return *joints;
    throw std::invalid_argument("Unknown robot module '" + module + "'");
  }

private:
  static std::optional<Names> find(const std::map<std::string, Names> & table, const std::string & name)
  {
    const auto it = table.find(name);
    if(it == table.end()) return std::nullopt;
    return it->second;
  }

  void record(StateCall call)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_calls_.push_back(std::move(call));
  }

  const double time_step_;
  std::atomic<bool> running_{false};
  mutable std::mutex mutex_;
  std::map<std::pair<std::string, ControlMode>, Joints> commands_;
  std::vector<StateCall> state_calls_;
  mutable std::vector<std::pair<std::string, ControlMode>> command_queries_;
  std::map<std::string, Names> robot_joint_names_;
  std::map<std::string, Names> module_joint_names_;
};

// ─── Fake driver ─────────────────────────────────────────────────────────────

/// One call made to a fake driver.
struct DriverCall
{
  std::string name;
  Joints values;
};

/// What a fake driver saw; outlives it.
class DriverProbe
{
public:
  std::atomic<int> syncs{0};
  /// While true, the driver's sync() blocks, so its interface sends no state.
  /// Set it before the manager starts to hold back a part's first state.
  std::atomic<bool> hold_state{false};

  void record(const std::string & name, const Joints & values = {})
  {
    std::lock_guard<std::mutex> lock(mutex_);
    calls_.push_back({name, values});
  }

  std::vector<DriverCall> calls() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return calls_;
  }

  long count(const std::string & name) const
  {
    const auto seen = calls();
    return std::count_if(seen.begin(), seen.end(), [&](const DriverCall & call) { return call.name == name; });
  }

  /// Whether the driver ever got `name` with exactly `values`.
  bool received(const std::string & name, const Joints & values) const
  {
    const auto seen = calls();
    return std::any_of(seen.begin(), seen.end(),
                       [&](const DriverCall & call) { return call.name == name && call.values == values; });
  }

  /// Name of the driver the interface asked its factory for.
  std::string driverName() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return driver_name_;
  }

  void setDriverName(const std::string & name)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    driver_name_ = name;
  }

  /// The address and config path the interface gave its driver factory.
  struct FactoryArgs
  {
    std::string ip;
    uint16_t port = 0;
    std::string config_path;
  };

  FactoryArgs factoryArgs() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return factory_args_;
  }

  void setFactoryArgs(FactoryArgs args)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    factory_args_ = std::move(args);
  }

private:
  mutable std::mutex mutex_;
  std::vector<DriverCall> calls_;
  std::string driver_name_;
  FactoryArgs factory_args_;
};

/// State reported by a fake driver.
struct DriverState
{
  Joints q{0.1, 0.2, 0.3};
  Joints qd{0.01, 0.02, 0.03};
  Joints tau{1.5, 2.5, 3.5};
  /// IMU and force sensor readings, keyed by the driver's (module's) names.
  robot_interface::IMUMap imus{};
  robot_interface::WrenchMap force_sensors{};
};

/// Driver that reports a fixed state and records every call into its probe.
class FakeDriver : public robot_interface::RobotDriver
{
public:
  FakeDriver(std::shared_ptr<DriverProbe> probe, DriverState state) : probe_(std::move(probe)), state_(std::move(state))
  {
  }

  ~FakeDriver() override
  {
    probe_->record("destroy");
  }

  void sync() override
  {
    while(probe_->hold_state) std::this_thread::sleep_for(2ms);
    std::this_thread::sleep_for(2ms);
    ++probe_->syncs;
  }

  Joints getActualQ() override
  {
    return state_.q;
  }

  Joints getActualQd() override
  {
    return state_.qd;
  }

  Joints getJointTorques() override
  {
    return state_.tau;
  }

  robot_interface::IMUMap getIMUs() override
  {
    return state_.imus;
  }

  robot_interface::WrenchMap getForceSensors() override
  {
    return state_.force_sensors;
  }

  void servoJ(const Joints & q) override
  {
    probe_->record("servoJ", q);
  }

  void speedJ(const Joints & qd) override
  {
    probe_->record("speedJ", qd);
  }

  void tauJ(const Joints & tau) override
  {
    probe_->record("tauJ", tau);
  }

  void stop() override
  {
    probe_->record("stop");
  }

private:
  std::shared_ptr<DriverProbe> probe_;
  DriverState state_;
};

// ─── In-process robot interface ──────────────────────────────────────────────

/// A RobotInterface running a FakeDriver in its own thread. With
/// `driver_fails`, its driver factory throws instead, so the interface answers
/// its init query with an error (a failed init handshake).
class InProcessInterface
{
public:
  InProcessInterface(const std::string & name,
                     const mc_rtc::Configuration & network,
                     DriverState state,
                     bool driver_fails = false)
  : name_(name), probe_(std::make_shared<DriverProbe>())
  {
    interface_ = std::make_unique<robot_interface::RobotInterface>(
        name, network,
        [probe = probe_, state, driver_fails](
            const std::string & driver_name, const std::string & ip, uint16_t port, const std::string & config_path,
            const std::vector<robot_interface::GripperInfo> &) -> std::shared_ptr<robot_interface::RobotDriver>
        {
          probe->setDriverName(driver_name);
          probe->setFactoryArgs({ip, port, config_path});
          if(driver_fails) throw std::runtime_error("FakeDriver failed to start (driver_fails)");
          return std::make_shared<FakeDriver>(probe, state);
        });
    result_ = std::async(std::launch::async, [this] { return interface_->run(interrupt_); });
  }

  ~InProcessInterface()
  {
    stop();
  }

  InProcessInterface(const InProcessInterface &) = delete;
  InProcessInterface & operator=(const InProcessInterface &) = delete;

  /// Stop the interface and close its link, as if its process died.
  void stop()
  {
    interrupt_ = true;
    probe_->hold_state = false;
    if(result_.valid()) result_.wait();
    interface_.reset();
  }

  /// Whether run() returned within `timeout`.
  bool finished(std::chrono::milliseconds timeout = 0ms)
  {
    return !result_.valid() || result_.wait_for(timeout) == std::future_status::ready;
  }

  const std::string & name() const
  {
    return name_;
  }

  DriverProbe & probe()
  {
    return *probe_;
  }

private:
  std::string name_;
  std::shared_ptr<DriverProbe> probe_;
  std::atomic<bool> interrupt_{false};
  std::unique_ptr<robot_interface::RobotInterface> interface_;
  std::future<bool> result_;
};

/// Stands in for a `uri interface` named `name`: answers its init query with
/// "OK" and records the configuration delivered with it, then sends nothing.
class InitSpy
{
public:
  InitSpy(const std::string & name, const mc_rtc::Configuration & network)
  : comm_(robot_comm::CommunicationFactory::makeCommunication(name, network))
  {
    comm_->setupClient();
    comm_->handleQuery(name + "/init",
                       [this](const robot_comm::ByteBuffer & payload) -> robot_comm::ByteBuffer
                       {
                         auto yaml = comm_->serializer()->deserialize<std::string>(robot_comm::MessageType::CONFIG,
                                                                                   payload.data(), payload.size());
                         {
                           std::lock_guard<std::mutex> lock(mutex_);
                           if(yaml) delivered_ = *yaml;
                         }
                         static const std::string ok = "OK";
                         return robot_comm::ByteBuffer(ok.begin(), ok.end());
                       });
  }

  /// The configuration delivered by the latest init query, if any.
  std::optional<mc_rtc::Configuration> delivered() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if(!delivered_) return std::nullopt;
    mc_rtc::Configuration config;
    config.loadData(*delivered_);
    return config;
  }

private:
  std::unique_ptr<robot_comm::Communication> comm_;
  mutable std::mutex mutex_;
  std::optional<std::string> delivered_;
};

// ─── The rig ─────────────────────────────────────────────────────────────────

/// Options of a flat robot added with ManagerRig::addRobot().
struct RobotOptions
{
  /// `controller.mode`.
  std::string mode = "position";
  /// `module` (only looked up for grippers today).
  std::string module = "env/ground";
  /// `robot_interface.driver`, given to the driver factory.
  std::string driver = "FakeDriver";
  /// State the fake driver reports.
  DriverState state{};
  /// Start the in-process interface (false: the robot never answers).
  bool start_interface = true;
  /// Make the interface's driver factory throw: the robot fails its init
  /// handshake.
  bool driver_fails = false;
};

/// Settings of one part of a robot added with ManagerRig::addRobotWithParts().
struct PartOptions
{
  /// The part's `module` (looked up with moduleJointNames()).
  std::string module;
  /// The part's `prefix`; not written when unset (default `<part>_`).
  std::optional<std::string> prefix{};
  /// `controller.mode`.
  std::string mode = "position";
  /// `controller.time_step`; the rig's time step when unset.
  std::optional<double> time_step{};
  /// `robot_interface.driver`, `ip`, `port`, and `config_path` (not written
  /// when empty) and `autostart` (not written when unset).
  std::string driver = "FakeDriver";
  std::string ip = "127.0.0.1";
  int port = 0;
  std::string config_path{};
  std::optional<bool> autostart{};
  /// `network_interface.connection_timeout_ms`.
  int connection_timeout_ms = 500;
  /// State the part's fake driver reports.
  DriverState state{};
  /// Start the part's in-process interface (false: the part never answers,
  /// unless a test starts an interface or an InitSpy for it).
  bool start_interface = true;
  /// Make the part's driver factory throw: the part fails its init handshake.
  bool driver_fails = false;
};

/// One part given to ManagerRig::addRobotWithParts(): the part's name suffix
/// (see ManagerRig::partName()) and its settings.
struct PartSpec
{
  std::string suffix;
  PartOptions options;
};

/// A manager built in-process from a configuration and a FakeController, with
/// in-process robot interfaces. Robot names (hence topics) are prefixed with
/// the running test's name.
class ManagerRig
{
public:
  /// `time_step`: the backend's timeStep() and every robot's
  /// `controller.time_step` unless a test changes the configuration.
  explicit ManagerRig(double time_step = 0.005)
  : prefix_("mgr_" + currentTestName() + "_"), time_step_(time_step),
    controller_(std::make_unique<FakeController>(time_step)), controller_ptr_(controller_.get())
  {
    config_.add("Timestep", time_step);

    // Files of this process and this rig only: another process may run the
    // same test at the same time. Short and without digits (see lettersOf()).
    static std::atomic<unsigned long> rigs{0};
    const auto base = std::filesystem::temp_directory_path()
                      / ("uri_mgr_" + lettersOf(static_cast<unsigned long>(::getpid())) + "_" + lettersOf(rigs++));
    const auto write = [](const std::filesystem::path & path, const std::string & content)
    {
      std::ofstream(path) << content;
      return path;
    };
    // Every node: no multicast scouting (only what the configuration names) and
    // no shared memory.
    const std::string isolated = R"(
  "scouting": { "multicast": { "enabled": false }, "gossip": { "enabled": false } },
  "transport": { "shared_memory": { "enabled": false } })";

    // The rig's router, which every session of the test connects to. It runs
    // for the whole rig, before the interfaces and the manager start and after
    // they stop.
    hub_socket_path_ = base.string() + ".sock";
    std::error_code ec;
    std::filesystem::remove(hub_socket_path_, ec);
    const auto hub_endpoint = "unixsock-stream/" + hub_socket_path_.string();
    hub_config_path_ = write(base.string() + "_hub.json5", R"({
  "mode": "router",
  "listen": { "endpoints": [")" + hub_endpoint + R"("] },)" + isolated
                                                               + R"(,
  "plugins": {}
})");
    hub_ = std::make_unique<zenoh::Session>(zenoh::Session::open(zenoh::Config::from_file(hub_config_path_.string())));

    // Sessions of the interfaces and the manager (network_interface.configuration).
    session_config_path_ = write(base.string() + "_session.json5", R"({
  "mode": "client",
  "connect": { "endpoints": [")" + hub_endpoint + R"("] },)" + isolated + R"(
})");

    // The router the manager launches, on a free port: the installed one listens
    // on a fixed port. Nothing connects to it.
    router_config_path_ = write(base.string() + "_router.json5", R"({
  "mode": "router",
  "listen": { "endpoints": ["tcp/127.0.0.1:0"] },)" + isolated + R"(,
  "plugins": {}
})");
    config_.add("ZenohRouter").add("configuration", router_config_path_.string());
    config_.add("Robots");
  }

  ~ManagerRig()
  {
    // The manager stops and destroys the backend before the interfaces go away.
    manager_.reset();
    controller_ptr_ = nullptr;
    interfaces_.clear();
    spies_.clear();
    hub_.reset();
    std::error_code ec;
    std::filesystem::remove(router_config_path_, ec);
    std::filesystem::remove(session_config_path_, ec);
    std::filesystem::remove(hub_config_path_, ec);
    std::filesystem::remove(hub_socket_path_, ec);
  }

  ManagerRig(const ManagerRig &) = delete;
  ManagerRig & operator=(const ManagerRig &) = delete;

  /// Name of a robot (and its topics) for this test.
  std::string robotName(const std::string & suffix) const
  {
    return prefix_ + suffix;
  }

  /// Network settings shared by the manager side and the interface side:
  /// Zenoh sessions connected to the rig's router only, without shared memory.
  /// (Through `protocol` alone, URI can only turn shared memory on, with
  /// `zenoh/shm`; plain `zenoh` keeps Zenoh's default, on. Hence a whole
  /// Zenoh configuration file.)
  mc_rtc::Configuration network() const
  {
    mc_rtc::Configuration network;
    network.add("protocol", std::string{"zenoh"});
    network.add("configuration", session_config_path_.string());
    network.add("connection_timeout_ms", 500);
    return network;
  }

  /// Add a flat robot under `Robots:` and, unless told otherwise, start its
  /// in-process interface. Returns the robot's full name.
  std::string addRobot(const std::string & suffix, const RobotOptions & options = {})
  {
    const auto name = robotName(suffix);
    auto robot = config_("Robots").add(name);
    robot.add("module", options.module);
    auto controller = robot.add("controller");
    controller.add("mode", options.mode);
    controller.add("time_step", time_step_);
    auto robot_interface = robot.add("robot_interface");
    robot_interface.add("driver", options.driver);
    robot_interface.add("ip", std::string{"127.0.0.1"});
    robot_interface.add("port", 0);
    robot.add("network_interface", network());
    // A flat robot is its module: same joints, same order.
    if(auto joints = controller_ptr_->moduleJointNamesSet(options.module))
    {
      controller_ptr_->setRobotJointNames(name, *joints);
    }
    if(options.start_interface) startInterface(name, options.state, options.driver_fails);
    return name;
  }

  /// Name of a part (its interface's name and topics) for this test. Part
  /// names share the robots' test prefix: suffixes must differ from robots'.
  std::string partName(const std::string & suffix) const
  {
    return prefix_ + suffix;
  }

  /// Add a robot with `parts:` under `Robots:`, of RobotModule `module`, and
  /// start the in-process interface of each part whose `start_interface` is
  /// set. Returns the robot's full name. The joint name tables (the robot's
  /// and each part module's) are left to the test.
  std::string addRobotWithParts(const std::string & suffix,
                                const std::string & module,
                                const std::vector<PartSpec> & parts)
  {
    const auto name = robotName(suffix);
    auto robot = config_("Robots").add(name);
    robot.add("module", module);
    auto parts_config = robot.add("parts");
    for(const auto & [part_suffix, options] : parts)
    {
      const auto part_name = partName(part_suffix);
      auto part = parts_config.add(part_name);
      part.add("module", options.module);
      if(options.prefix) part.add("prefix", *options.prefix);
      auto controller = part.add("controller");
      controller.add("mode", options.mode);
      controller.add("time_step", options.time_step.value_or(time_step_));
      auto robot_interface = part.add("robot_interface");
      robot_interface.add("driver", options.driver);
      robot_interface.add("ip", options.ip);
      robot_interface.add("port", options.port);
      if(!options.config_path.empty()) robot_interface.add("config_path", options.config_path);
      if(options.autostart) robot_interface.add("autostart", *options.autostart);
      auto network_interface = network();
      network_interface.add("connection_timeout_ms", options.connection_timeout_ms);
      part.add("network_interface", network_interface);
      if(options.start_interface) startInterface(part_name, options.state, options.driver_fails);
    }
    return name;
  }

  /// Start an in-process interface named `name` (a full robot or part name).
  /// With `driver_fails`, its driver factory throws (failed init handshake).
  InProcessInterface & startInterface(const std::string & name, DriverState state = {}, bool driver_fails = false)
  {
    auto & slot = interfaces_[name];
    slot = std::make_unique<InProcessInterface>(name, network(), std::move(state), driver_fails);
    return *slot;
  }

  /// Stand in for the interface named `name` (a full robot or part name) with
  /// an InitSpy recording the configuration the manager delivers to it.
  InitSpy & startInitSpy(const std::string & name)
  {
    auto & slot = spies_[name];
    slot = std::make_unique<InitSpy>(name, network());
    return *slot;
  }

  InitSpy & spy(const std::string & name)
  {
    return *spies_.at(name);
  }

  /// The manager configuration built so far (mc_rtc.yaml-shaped).
  mc_rtc::Configuration & config()
  {
    return config_;
  }

  /// Build the manager. Blocks until every robot answered its init query.
  void startManager()
  {
    if(!controller_) throw std::logic_error("ManagerRig::startManager called twice");
    manager_ = std::make_unique<robot_manager::RobotManager>(config_, std::move(controller_), interrupt_);
  }

  robot_manager::RobotManager & manager()
  {
    return *manager_;
  }

  /// The fake backend; valid until the rig is destroyed.
  FakeController & controller()
  {
    return *controller_ptr_;
  }

  InProcessInterface & interface(const std::string & name)
  {
    return *interfaces_.at(name);
  }

  DriverProbe & probe(const std::string & name)
  {
    return interface(name).probe();
  }

  /// Interrupt flag given to the manager.
  std::atomic<bool> & interrupt()
  {
    return interrupt_;
  }

private:
  std::string prefix_;
  double time_step_;
  mc_rtc::Configuration config_;
  std::filesystem::path router_config_path_;
  std::filesystem::path hub_config_path_;
  std::filesystem::path hub_socket_path_;
  std::filesystem::path session_config_path_;
  /// The rig's router; see network().
  std::unique_ptr<zenoh::Session> hub_;
  std::atomic<bool> interrupt_{false};
  std::map<std::string, std::unique_ptr<InProcessInterface>> interfaces_;
  std::map<std::string, std::unique_ptr<InitSpy>> spies_;
  std::unique_ptr<FakeController> controller_;
  FakeController * controller_ptr_;
  std::unique_ptr<robot_manager::RobotManager> manager_;
};

} // namespace manager_test
