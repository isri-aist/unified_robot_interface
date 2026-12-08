#include <robot_interface/PluginLoader.h>
#include <robot_interface/RobotDriverTemplate.h>
#include <robot_interface/driver/GripperInfo.h>

#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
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

TEST(DriverFake, ReportsConfiguredStartingPositions)
{
  TempYaml yaml("joints: 3\nq0: [0.0, 0.5, -0.5]\n");
  Loaded fake(yaml.path.string());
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

TEST(DriverFake, SpeedJIntegratesOverConfiguredPeriod)
{
  TempYaml yaml("joints: 2\nq0: [0.0, 0.5]\nperiod: 0.01\n");
  Loaded fake(yaml.path.string());
  for(int i = 0; i < 10; ++i) fake.driver->speedJ({1.0, 3.0});
  expectNear(fake.driver->getActualQ(), {0.1, 0.8}, 1e-9);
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

TEST(DriverFake, InvalidConfigIsRejectedNamingTheFile)
{
  EXPECT_THROW(Loaded{""}, std::runtime_error);

  const auto missing = (std::filesystem::path(::testing::TempDir()) / "driver_fake_does_not_exist.yaml").string();
  std::filesystem::remove(missing);
  try
  {
    Loaded loaded(missing);
    ADD_FAILURE() << "accepted a missing file";
  }
  catch(const std::runtime_error & e)
  {
    EXPECT_NE(std::string(e.what()).find(missing), std::string::npos) << e.what();
  }

  for(const char * content : {
          // Invalid YAML
          "joints: [1, 2\nq0: {\n",
          // No joints
          "q0: [0.0, 1.0]\n",
          // Non-positive joints
          "joints: 0\n",
          "joints: -2\n",
          // q0 of the wrong size
          "joints: 3\nq0: [0.0, 1.0]\n",
          "joints: 1\nq0: [0.0, 1.0]\n",
          // Non-positive period
          "joints: 1\nperiod: 0\n",
          "joints: 1\nperiod: -0.001\n",
      })
  {
    expectRejected(content);
  }
}
