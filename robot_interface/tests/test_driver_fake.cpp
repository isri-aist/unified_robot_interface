#include <robot_interface/PluginLoader.h>
#include <robot_interface/RobotDriverTemplate.h>
#include <robot_interface/RobotInterface.h>
#include <robot_interface/driver/GripperInfo.h>

#include <gtest/gtest.h>

#include <robot_comm/CommunicationFactory.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace robot_interface;
using namespace std::chrono_literals;

namespace
{

using Joints = std::vector<double>;

const std::string fake_dir = FAKE_DRIVER_DIR;

std::string testName()
{
  return testing::UnitTest::GetInstance()->current_test_info()->name();
}

// YAML file in the test temp dir, named after the current test, removed on destruction.
struct TempYaml
{
  explicit TempYaml(const std::string & content)
  : path(std::filesystem::path(::testing::TempDir()) / ("driver_fake_" + testName() + ".yaml"))
  {
    std::ofstream(path) << content;
  }
  ~TempYaml()
  {
    std::filesystem::remove(path);
  }
  std::filesystem::path path;
};

// RobotDriverFake loaded by name from the build tree; the loader (which owns
// the library) outlives the driver.
class Loaded
{
public:
  explicit Loaded(const std::string & config_path)
  {
    const std::vector<GripperInfo> grippers;
    driver = loader_.load("RobotDriverFake", std::string{"127.0.0.1"}, uint16_t{0}, config_path, grippers);
    if(!driver) throw std::logic_error("RobotDriverFake not loaded");
  }

private:
  PluginLoader<RobotDriver> loader_{"ROBOT_DRIVER_PLUGIN",
                                    {fake_dir},
                                    false,
                                    PluginAbi{ROBOT_DRIVER_ABI_SYMBOL, ROBOT_DRIVER_ABI_VERSION}};

public:
  std::shared_ptr<RobotDriver> driver;
};

void expectNear(const Joints & actual, const Joints & expected, double tolerance = 1e-12)
{
  ASSERT_EQ(actual.size(), expected.size());
  for(size_t i = 0; i < expected.size(); ++i) EXPECT_NEAR(actual[i], expected[i], tolerance) << "joint " << i;
}

// The constructor refuses `content` with a runtime_error naming the file.
void expectRejected(const std::string & content)
{
  TempYaml yaml(content);
  try
  {
    Loaded loaded(yaml.path.string());
    ADD_FAILURE() << "accepted:\n" << content;
  }
  catch(const std::runtime_error & e)
  {
    EXPECT_NE(std::string(e.what()).find(yaml.path.string()), std::string::npos)
        << "message does not name the file: " << e.what();
  }
}

} // namespace

// ─── Loading and starting positions ──────────────────────────────────────────

TEST(DriverFake, LoadsByNameFromItsBuildDirectory)
{
  PluginLoader<RobotDriver> loader("ROBOT_DRIVER_PLUGIN", {fake_dir}, false,
                                   PluginAbi{ROBOT_DRIVER_ABI_SYMBOL, ROBOT_DRIVER_ABI_VERSION});
  const auto names = loader.available();
  EXPECT_NE(std::find(names.begin(), names.end(), "RobotDriverFake"), names.end());
}

TEST(DriverFake, ReportsConfiguredStartingPositions)
{
  TempYaml yaml("joints: 3\nq0: [0.0, 0.5, -0.5]\n");
  Loaded fake(yaml.path.string());
  EXPECT_EQ(fake.driver->getActualQ(), (Joints{0.0, 0.5, -0.5}));
  EXPECT_EQ(fake.driver->getActualQ(), (Joints{0.0, 0.5, -0.5}));
}

TEST(DriverFake, StartingPositionsDefaultToZeros)
{
  TempYaml yaml("joints: 4\n");
  Loaded fake(yaml.path.string());
  EXPECT_EQ(fake.driver->getActualQ(), (Joints{0.0, 0.0, 0.0, 0.0}));
}

// ─── Commands ────────────────────────────────────────────────────────────────

TEST(DriverFake, ServoJSetsPositions)
{
  TempYaml yaml("joints: 3\nq0: [0.1, 0.2, 0.3]\n");
  Loaded fake(yaml.path.string());
  fake.driver->servoJ({1.0, 2.0, 3.0});
  EXPECT_EQ(fake.driver->getActualQ(), (Joints{1.0, 2.0, 3.0}));
  fake.driver->servoJ({-1.0, 0.0, 4.0});
  EXPECT_EQ(fake.driver->getActualQ(), (Joints{-1.0, 0.0, 4.0}));
}

TEST(DriverFake, SpeedJIntegratesOverDefaultPeriod)
{
  TempYaml yaml("joints: 2\nq0: [1.0, -1.0]\n");
  Loaded fake(yaml.path.string());
  fake.driver->speedJ({1.0, -2.0});
  expectNear(fake.driver->getActualQ(), {1.001, -1.002});
  fake.driver->speedJ({1.0, -2.0});
  expectNear(fake.driver->getActualQ(), {1.002, -1.004});
}

TEST(DriverFake, SpeedJIntegratesOverConfiguredPeriod)
{
  TempYaml yaml("joints: 2\nq0: [0.0, 0.5]\nperiod: 0.01\n");
  Loaded fake(yaml.path.string());
  for(int i = 0; i < 10; ++i) fake.driver->speedJ({1.0, 3.0});
  expectNear(fake.driver->getActualQ(), {0.1, 0.8}, 1e-9);
}

TEST(DriverFake, SpeedJContinuesFromServoJ)
{
  TempYaml yaml("joints: 1\nperiod: 0.5\n");
  Loaded fake(yaml.path.string());
  fake.driver->servoJ({2.0});
  fake.driver->speedJ({1.0});
  expectNear(fake.driver->getActualQ(), {2.5});
}

TEST(DriverFake, TauJDoesNotMoveJoints)
{
  TempYaml yaml("joints: 2\nq0: [0.3, 0.4]\n");
  Loaded fake(yaml.path.string());
  fake.driver->tauJ({5.0, -5.0});
  EXPECT_EQ(fake.driver->getActualQ(), (Joints{0.3, 0.4}));
}

TEST(DriverFake, WrongSizeCommandsThrowAndChangeNothing)
{
  TempYaml yaml("joints: 3\nq0: [0.1, 0.2, 0.3]\nreport_velocities: true\nreport_torques: true\n");
  Loaded fake(yaml.path.string());
  fake.driver->tauJ({1.0, 2.0, 3.0});
  fake.driver->speedJ({1.0, 1.0, 1.0});
  const auto q = fake.driver->getActualQ();
  const auto qd = fake.driver->getActualQd();
  const auto tau = fake.driver->getJointTorques();

  for(const auto & wrong : {Joints{}, Joints{1.0, 2.0}, Joints{1.0, 2.0, 3.0, 4.0}})
  {
    EXPECT_THROW(fake.driver->servoJ(wrong), std::invalid_argument) << wrong.size();
    EXPECT_THROW(fake.driver->speedJ(wrong), std::invalid_argument) << wrong.size();
    EXPECT_THROW(fake.driver->tauJ(wrong), std::invalid_argument) << wrong.size();
  }
  EXPECT_EQ(fake.driver->getActualQ(), q);
  EXPECT_EQ(fake.driver->getActualQd(), qd);
  EXPECT_EQ(fake.driver->getJointTorques(), tau);
}

// ─── Velocities and torques ──────────────────────────────────────────────────

TEST(DriverFake, NoVelocitiesOrTorquesByDefault)
{
  TempYaml yaml("joints: 2\n");
  Loaded fake(yaml.path.string());
  EXPECT_TRUE(fake.driver->getActualQd().empty());
  EXPECT_TRUE(fake.driver->getJointTorques().empty());
  fake.driver->speedJ({1.0, 2.0});
  fake.driver->tauJ({3.0, 4.0});
  EXPECT_TRUE(fake.driver->getActualQd().empty());
  EXPECT_TRUE(fake.driver->getJointTorques().empty());
}

TEST(DriverFake, NoVelocitiesOrTorquesWhenDisabledExplicitly)
{
  TempYaml yaml("joints: 2\nreport_velocities: false\nreport_torques: false\n");
  Loaded fake(yaml.path.string());
  fake.driver->speedJ({1.0, 2.0});
  fake.driver->tauJ({3.0, 4.0});
  EXPECT_TRUE(fake.driver->getActualQd().empty());
  EXPECT_TRUE(fake.driver->getJointTorques().empty());
}

TEST(DriverFake, ReportsVelocityOfLastCommandWhenConfigured)
{
  TempYaml yaml("joints: 2\nq0: [1.0, 1.0]\nperiod: 0.1\nreport_velocities: true\n");
  Loaded fake(yaml.path.string());
  EXPECT_EQ(fake.driver->getActualQd(), (Joints{0.0, 0.0}));

  fake.driver->speedJ({0.5, -0.5});
  EXPECT_EQ(fake.driver->getActualQd(), (Joints{0.5, -0.5}));

  // servoJ: position change over the period, from q = {1.05, 0.95}
  fake.driver->servoJ({1.25, 0.95});
  expectNear(fake.driver->getActualQd(), {2.0, 0.0}, 1e-9);

  fake.driver->tauJ({1.0, 1.0});
  EXPECT_EQ(fake.driver->getActualQd(), (Joints{0.0, 0.0}));

  // Torques are still not reported
  EXPECT_TRUE(fake.driver->getJointTorques().empty());
}

TEST(DriverFake, ReportsLastTorqueCommandWhenConfigured)
{
  TempYaml yaml("joints: 2\nreport_torques: true\n");
  Loaded fake(yaml.path.string());
  EXPECT_EQ(fake.driver->getJointTorques(), (Joints{0.0, 0.0}));

  fake.driver->tauJ({3.0, -4.0});
  EXPECT_EQ(fake.driver->getJointTorques(), (Joints{3.0, -4.0}));
  fake.driver->tauJ({1.0, 2.0});
  EXPECT_EQ(fake.driver->getJointTorques(), (Joints{1.0, 2.0}));

  // Velocities are still not reported
  EXPECT_TRUE(fake.driver->getActualQd().empty());
}

// ─── Pacing ──────────────────────────────────────────────────────────────────

TEST(DriverFake, SyncPacesThePeriod)
{
  TempYaml yaml("joints: 1\nperiod: 0.02\n");
  Loaded fake(yaml.path.string());
  fake.driver->sync();
  const auto start = std::chrono::steady_clock::now();
  for(int i = 0; i < 10; ++i) fake.driver->sync();
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_GE(elapsed, 190ms);
  EXPECT_LT(elapsed, 1s);
}

// ─── Invalid configuration ───────────────────────────────────────────────────

TEST(DriverFake, EmptyConfigPathIsRejected)
{
  EXPECT_THROW(Loaded{""}, std::runtime_error);
}

TEST(DriverFake, MissingFileIsRejectedWithItsPath)
{
  const auto path = (std::filesystem::path(::testing::TempDir()) / "driver_fake_does_not_exist.yaml").string();
  std::filesystem::remove(path);
  try
  {
    Loaded loaded(path);
    ADD_FAILURE() << "accepted a missing file";
  }
  catch(const std::runtime_error & e)
  {
    EXPECT_NE(std::string(e.what()).find(path), std::string::npos) << e.what();
  }
}

TEST(DriverFake, InvalidYamlIsRejected)
{
  expectRejected("joints: [1, 2\nq0: {\n");
}

TEST(DriverFake, MissingJointsIsRejected)
{
  expectRejected("q0: [0.0, 1.0]\n");
}

TEST(DriverFake, NonPositiveJointsIsRejected)
{
  expectRejected("joints: 0\n");
  expectRejected("joints: -2\n");
}

TEST(DriverFake, WrongSizeQ0IsRejected)
{
  expectRejected("joints: 3\nq0: [0.0, 1.0]\n");
  expectRejected("joints: 1\nq0: [0.0, 1.0]\n");
}

TEST(DriverFake, NonPositivePeriodIsRejected)
{
  expectRejected("joints: 1\nperiod: 0\n");
  expectRejected("joints: 1\nperiod: -0.001\n");
}

// ─── Through the robot interface ─────────────────────────────────────────────

namespace
{

bool waitFor(const std::function<bool()> & condition, std::chrono::milliseconds timeout = 3s)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while(std::chrono::steady_clock::now() < deadline)
  {
    if(condition()) return true;
    std::this_thread::sleep_for(5ms);
  }
  return condition();
}

bool positionNear(const std::optional<robot_comm::State> & state, const Joints & expected, double tolerance)
{
  if(!state || state->position.size() != expected.size()) return false;
  for(size_t i = 0; i < expected.size(); ++i)
  {
    if(std::abs(state->position[i] - expected[i]) > tolerance) return false;
  }
  return true;
}

// A RobotInterface loading RobotDriverFake by name, in its own thread, and the
// manager side of its link.
class FakeRig
{
public:
  FakeRig(const std::string & mode, const std::string & config_path)
  : name_(std::string{"driver_fake_"} + testName()), network_(networkConfig())
  {
    interface_ = std::make_unique<RobotInterface>(name_, network_, RobotInterface::DriverFactory{},
                                                  std::vector<std::string>{fake_dir});
    result_ = std::async(std::launch::async, [this] { return interface_->run(interrupt_); });

    manager = robot_comm::CommunicationFactory::makeCommunication(name_, network_);
    manager->setupServer();

    mc_rtc::Configuration robot_config;
    robot_config.add("controller").add("mode", mode);
    auto ri = robot_config.add("robot_interface");
    ri.add("driver", std::string{"RobotDriverFake"});
    ri.add("config_path", config_path);
    const auto payload = manager->serializer()->serialize(robot_config.dump());

    const bool initialized = waitFor(
        [&]
        {
          const auto reply = manager->query(name_ + "/init", payload, 500ms);
          if(reply) init_reply = std::string(reply->begin(), reply->end());
          return reply.has_value();
        });
    if(!initialized) throw std::runtime_error("RobotInterface did not answer the init query");
  }

  ~FakeRig()
  {
    interrupt_ = true;
    if(result_.valid()) result_.wait();
  }

  // Latest state the manager side received, polled from the role's receive
  // topic ({name}/state); nullopt until one arrives.
  std::optional<robot_comm::State> lastState()
  {
    const auto rx = manager->receive();
    if(rx && !rx->empty())
    {
      auto state =
          manager->serializer()->deserialize<robot_comm::State>(robot_comm::MessageType::STATE, rx->data(), rx->size());
      if(state) last_state_ = std::move(state);
    }
    return last_state_;
  }

  std::string init_reply;
  std::unique_ptr<robot_comm::Communication> manager;

private:
  static mc_rtc::Configuration networkConfig()
  {
    mc_rtc::Configuration config;
    config.add("protocol", std::string{"zenoh"});
    // Commands are resent in a loop: keep the watchdog out of the picture
    config.add("connection_timeout_ms", 60000);
    return config;
  }

  std::string name_;
  mc_rtc::Configuration network_;
  std::atomic<bool> interrupt_{false};
  std::unique_ptr<RobotInterface> interface_;
  std::future<bool> result_;
  std::optional<robot_comm::State> last_state_;
};

} // namespace

TEST(DriverFakeInterface, PublishesStartingPositionsThenFollowsPositionCommands)
{
  TempYaml yaml("joints: 3\nq0: [0.1, 0.2, 0.3]\n");
  FakeRig rig("position", yaml.path.string());
  ASSERT_EQ(rig.init_reply, "OK");

  ASSERT_TRUE(waitFor([&] { return rig.lastState().has_value(); })) << "no state received";
  EXPECT_EQ(rig.lastState()->position, (Joints{0.1, 0.2, 0.3}));
  EXPECT_TRUE(rig.lastState()->velocity.empty());

  robot_comm::Command command;
  command.position = {1.0, 2.0, 3.0};
  EXPECT_TRUE(waitFor(
      [&]
      {
        rig.manager->send(rig.manager->encode(command));
        return rig.lastState()->position == command.position;
      }))
      << "state did not follow the position command";
}

TEST(DriverFakeInterface, IntegratesVelocityCommands)
{
  TempYaml yaml("joints: 2\nq0: [0.0, 1.0]\n");
  FakeRig rig("velocity", yaml.path.string());
  ASSERT_EQ(rig.init_reply, "OK");
  ASSERT_TRUE(waitFor([&] { return positionNear(rig.lastState(), {0.0, 1.0}, 1e-12); })) << "no starting state";

  // 1 rad/s on joint 0, -1 rad/s on joint 1: the positions move away from q0
  robot_comm::Command command;
  command.velocity = {1.0, -1.0};
  EXPECT_TRUE(waitFor(
      [&]
      {
        rig.manager->send(rig.manager->encode(command));
        const auto state = rig.lastState();
        return state && state->position.size() == 2 && state->position[0] > 0.05 && state->position[1] < 0.95;
      }))
      << "state did not integrate the velocity command";
}

TEST(DriverFakeInterface, InvalidConfigFailsInit)
{
  TempYaml yaml("q0: [0.0]\n");
  FakeRig rig("position", yaml.path.string());
  EXPECT_NE(rig.init_reply, "OK");
  EXPECT_NE(rig.init_reply.find(yaml.path.string()), std::string::npos)
      << "reply does not name the file: " << rig.init_reply;
}
