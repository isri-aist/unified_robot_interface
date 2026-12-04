// Robots made of several parts, through the manager seam: each part is an
// in-process interface with its own fake driver, and the fake backend sees
// whole robots only (spec: .scratch/multi-part-robots/spec.md, ADRs 0005 and
// 0006).
#include "manager_fixture.h"

#include <robot_interface/RobotParts.h>

#include <mc_rtc/Configuration.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

using namespace manager_test;

namespace
{

/// A fake driver state with positions `q`, and zero velocities and torques of
/// the same size.
DriverState stateOf(const Joints & q)
{
  DriverState state;
  state.q = q;
  state.qd = Joints(q.size(), 0.0);
  state.tau = Joints(q.size(), 0.0);
  return state;
}

PartOptions partOf(const std::string & module, std::optional<std::string> prefix, const Joints & q)
{
  PartOptions options;
  options.module = module;
  options.prefix = std::move(prefix);
  options.state = stateOf(q);
  return options;
}

/// A two-part robot, built on its base (`prefix: ""`), with an arm under the
/// default prefix. Robot joints interleave the parts' joints, and the arm's
/// module order differs from the robot's.
struct TwoPartRobot
{
  std::string robot;
  std::string base;
  std::string arm;

  // Base module: (base_x, base_y). Arm module: (elbow, shoulder).
  // Robot: (base_x, <arm>_shoulder, base_y, <arm>_elbow).
  Joints base_q{1.0, 2.0};
  Joints arm_q{10.0, 20.0};
  Joints merged_q{1.0, 20.0, 2.0, 10.0};

  Joints command{100.0, 200.0, 300.0, 400.0};
  Joints base_command{100.0, 300.0};
  Joints arm_command{400.0, 200.0};
};

TwoPartRobot addTwoPartRobot(ManagerRig & rig)
{
  TwoPartRobot r;
  r.base = rig.partName("base");
  r.arm = rig.partName("arm");

  auto base = partOf("Base", std::string{}, r.base_q);
  base.driver = "BaseDriver";
  auto arm = partOf("Arm", std::nullopt, r.arm_q);
  arm.driver = "ArmDriver";

  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x", "base_y"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"elbow", "shoulder"});
  r.robot = rig.addRobotWithParts("callm", "CallM", {{"base", base}, {"arm", arm}});
  backend.setJointNames(JointNamesOf::ROBOT, r.robot, {"base_x", r.arm + "_shoulder", "base_y", r.arm + "_elbow"});
  return r;
}

} // namespace

TEST(ManagerRobotParts, TwoPartsReachTheBackendAsOneRobot)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig);

  rig.startManager();

  auto & backend = rig.controller();
  EXPECT_EQ(backend.initialize_robots_calls, 1);
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderValues", r.robot) == r.merged_q; }))
      << "The backend never got the parts' positions merged in the robot's joint order";
  EXPECT_EQ(backend.count("initializeRobot", r.robot), 1);
  EXPECT_EQ(backend.last("initializeRobot", r.robot), r.merged_q);
  EXPECT_TRUE(waitFor([&] { return backend.runs > 0; })) << "The backend never ran once the robot was initialized";

  for(const auto & call : backend.stateCalls())
  {
    EXPECT_EQ(call.robot, r.robot) << "The backend got a " << call.kind << " call for '" << call.robot
                                   << "', which is not a robot";
  }
  EXPECT_EQ(rig.probe(r.base).driverName(), "BaseDriver");
  EXPECT_EQ(rig.probe(r.arm).driverName(), "ArmDriver");
}

TEST(ManagerRobotParts, EachPartDriverGetsItsOwnJointsInItsModuleOrder)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig);
  rig.controller().setCommand(r.robot, ControlMode::POSITION, r.command);

  rig.startManager();

  EXPECT_TRUE(waitFor([&] { return rig.probe(r.base).received("servoJ", r.base_command); }))
      << "The base's driver never got its share of the robot's command";
  EXPECT_TRUE(waitFor([&] { return rig.probe(r.arm).received("servoJ", r.arm_command); }))
      << "The arm's driver never got its share of the robot's command, in its module's order";
  for(const auto & [robot, mode] : rig.controller().commandQueries())
  {
    EXPECT_EQ(robot, r.robot) << "The backend was asked the command of '" << robot << "', which is not a robot";
  }
}

TEST(ManagerRobotParts, RobotWaitsForEveryPart)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig);
  rig.controller().setCommand(r.robot, ControlMode::POSITION, r.command);
  rig.probe(r.arm).hold_state = true;

  rig.startManager();

  // The base runs and sends states; the arm sends none.
  auto & backend = rig.controller();
  ASSERT_TRUE(waitFor([&] { return rig.probe(r.base).syncs > 50; }));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(backend.count("initializeRobot", r.robot), 0) << "The robot was initialized from one part's state";
  EXPECT_EQ(backend.count("setEncoderValues", r.robot), 0);
  EXPECT_EQ(backend.runs, 0) << "The backend ran before every part had sent a state";
  EXPECT_FALSE(rig.probe(r.base).received("servoJ", r.base_command)) << "A part was commanded before its robot was "
                                                                        "initialized";

  rig.probe(r.arm).hold_state = false;

  EXPECT_TRUE(waitFor([&] { return backend.count("initializeRobot", r.robot) == 1; }))
      << "The robot was never initialized once both parts had sent a state";
  EXPECT_EQ(backend.last("initializeRobot", r.robot), r.merged_q);
  EXPECT_TRUE(waitFor([&] { return backend.runs > 0; }));
  EXPECT_TRUE(waitFor([&] { return rig.probe(r.base).received("servoJ", r.base_command); }));
  EXPECT_TRUE(waitFor([&] { return rig.probe(r.arm).received("servoJ", r.arm_command); }));
}

TEST(ManagerRobotParts, DefaultExplicitAndEmptyPrefixesMapEachPart)
{
  ManagerRig rig;
  const auto base = rig.partName("base");
  const auto arm = rig.partName("arm");
  const auto tool = rig.partName("tool");
  auto & backend = rig.controller();
  // Arm and tool modules share joint names: only their prefixes tell them apart.
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"x", "y"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"j1", "j2"});
  backend.setJointNames(JointNamesOf::MODULE, "Tool", {"j1"});
  const auto robot = rig.addRobotWithParts("robot", "Robot",
                                           {{"base", partOf("Base", std::string{}, {1.0, 2.0})},
                                            {"arm", partOf("Arm", std::nullopt, {10.0, 20.0})},
                                            {"tool", partOf("Tool", std::string{"gripper_"}, {100.0})}});
  backend.setJointNames(JointNamesOf::ROBOT, robot, {"gripper_j1", arm + "_j2", "x", arm + "_j1", "y"});
  backend.setCommand(robot, ControlMode::POSITION, {-1.0, -2.0, -3.0, -4.0, -5.0});

  rig.startManager();

  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderValues", robot) == Joints{100.0, 20.0, 1.0, 10.0, 2.0}; }))
      << "The parts' positions did not land on the robot's joints named by their prefixes";
  EXPECT_TRUE(waitFor([&] { return rig.probe(base).received("servoJ", {-3.0, -5.0}); })) << "prefix: \"\"";
  EXPECT_TRUE(waitFor([&] { return rig.probe(arm).received("servoJ", {-4.0, -2.0}); })) << "default prefix <part>_";
  EXPECT_TRUE(waitFor([&] { return rig.probe(tool).received("servoJ", {-1.0}); })) << "explicit prefix";
}

TEST(ManagerRobotParts, EachPartGetsOnlyItsOwnSettings)
{
  ManagerRig rig;
  const auto base_name = rig.partName("base");
  const auto arm_name = rig.partName("arm");

  PartOptions base;
  base.module = "Base";
  base.prefix = "";
  base.driver = "BaseDriver";
  base.ip = "/dev/base";
  base.port = 11;
  base.config_path = "/etc/base_driver.yaml";
  base.autostart = false;
  base.time_step = 0.001;
  base.connection_timeout_ms = 600;
  base.start_interface = false;

  PartOptions arm;
  arm.module = "Arm";
  arm.mode = "position";
  arm.driver = "ArmDriver";
  arm.ip = "10.0.0.2";
  arm.port = 22;
  arm.config_path = "/etc/arm_driver.yaml";
  arm.connection_timeout_ms = 700;
  arm.start_interface = false;

  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"elbow"});
  const auto robot = rig.addRobotWithParts("callm", "CallM", {{"base", base}, {"arm", arm}});
  backend.setJointNames(JointNamesOf::ROBOT, robot, {"base_x", arm_name + "_elbow"});
  rig.startInitSpy(base_name);
  rig.startInitSpy(arm_name);

  rig.startManager();

  const auto base_delivered = rig.spy(base_name).delivered();
  const auto arm_delivered = rig.spy(arm_name).delivered();
  ASSERT_TRUE(base_delivered) << "The base part got no init query";
  ASSERT_TRUE(arm_delivered) << "The arm part got no init query";

  const auto expectSettings = [](const mc_rtc::Configuration & got, const PartOptions & want, const std::string & label)
  {
    SCOPED_TRACE(label + " delivered:\n" + got.dump(true));
    EXPECT_FALSE(got.has("parts"));
    EXPECT_EQ(got("module", std::string{}), want.module);
    EXPECT_EQ(got("controller")("mode", std::string{}), want.mode);
    EXPECT_DOUBLE_EQ(got("controller")("time_step", 0.0), want.time_step.value_or(0.005));
    const auto ri = got("robot_interface");
    EXPECT_EQ(ri("driver", std::string{}), want.driver);
    EXPECT_EQ(ri("ip", std::string{}), want.ip);
    EXPECT_EQ(ri("port", -1), want.port);
    EXPECT_EQ(ri("config_path", std::string{}), want.config_path);
    EXPECT_EQ(ri("autostart", false), want.autostart.value_or(false));
    if(!want.autostart) EXPECT_FALSE(ri.has("autostart"));
    EXPECT_EQ(got("network_interface")("protocol", std::string{}), "zenoh");
    EXPECT_EQ(got("network_interface")("connection_timeout_ms", -1), want.connection_timeout_ms);
  };
  expectSettings(*base_delivered, base, "base");
  expectSettings(*arm_delivered, arm, "arm");

  // Nothing of the other part leaks in.
  const auto base_dump = base_delivered->dump();
  const auto arm_dump = arm_delivered->dump();
  for(const auto & other : {arm.driver, arm.ip, arm.config_path, std::string{"700"}})
  {
    EXPECT_EQ(base_dump.find(other), std::string::npos) << "The base part got the arm's '" << other << "'";
  }
  for(const auto & other : {base.driver, base.ip, base.config_path, std::string{"600"}})
  {
    EXPECT_EQ(arm_dump.find(other), std::string::npos) << "The arm part got the base's '" << other << "'";
  }
}

TEST(ManagerRobotParts, FlatRobotRunsAlongsideARobotWithParts)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig);
  DriverState flat_state;
  flat_state.q = {0.4, -0.5, 0.6};
  RobotOptions flat_options;
  flat_options.state = flat_state;
  const auto flat = rig.addRobot("ur", flat_options);
  const Joints flat_command{7.0, 8.0, 9.0};
  rig.controller().setCommand(flat, ControlMode::POSITION, flat_command);
  rig.controller().setCommand(r.robot, ControlMode::POSITION, r.command);

  rig.startManager();

  auto & backend = rig.controller();
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderValues", flat) == flat_state.q; }));
  EXPECT_EQ(backend.last("initializeRobot", flat), flat_state.q);
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderValues", r.robot) == r.merged_q; }));
  EXPECT_TRUE(waitFor([&] { return rig.probe(flat).received("servoJ", flat_command); }));
  EXPECT_TRUE(waitFor([&] { return rig.probe(r.arm).received("servoJ", r.arm_command); }));
  EXPECT_TRUE(waitFor([&] { return backend.runs > 0; }));
}

// Every manager configuration shipped in robot_manager/etc/ (a file with a
// `Robots:` section; the others there are driver configurations) must be read.
// The flat ones read as robots of one part named after the robot, with an
// empty prefix; the CallM ones, with `parts:`, as the robot `callm` made of the
// parts `triorb` (prefix "") and `ur5e` (prefix "ur5e_").
TEST(ManagerEtcConfigurations, EveryConfigurationIsReadAsFlatOrCallMRobots)
{
  namespace fs = std::filesystem;
  std::vector<fs::path> files;
  for(const auto & entry : fs::directory_iterator(URI_MANAGER_ETC_DIR))
  {
    if(entry.path().extension() == ".yaml") files.push_back(entry.path());
  }
  std::sort(files.begin(), files.end());

  size_t flatFiles = 0;
  size_t callmFiles = 0;
  for(const auto & file : files)
  {
    SCOPED_TRACE(file.string());
    const mc_rtc::Configuration config(file.string());
    const bool isManagerConfiguration = file.filename().string().rfind("mc_rtc", 0) == 0;
    ASSERT_EQ(config.has("Robots"), isManagerConfiguration) << "Only the mc_rtc*.yaml files are manager configurations";
    if(!isManagerConfiguration) continue;

    const auto entries = config("Robots");
    std::vector<robot_manager::RobotConfig> robots;
    try
    {
      robots = robot_manager::readRobots(entries, config("Timestep"));
    }
    catch(const std::exception & e)
    {
      ADD_FAILURE() << "readRobots threw: " << e.what();
      continue;
    }
    ASSERT_EQ(robots.size(), entries.keys().size());

    const auto keys = entries.keys();
    const bool hasParts =
        std::any_of(keys.begin(), keys.end(), [&](const std::string & key) { return entries(key).has("parts"); });
    if(hasParts)
    {
      ++callmFiles;
      ASSERT_EQ(robots.size(), 1u);
      const auto & robot = robots.front();
      EXPECT_EQ(robot.name, "callm");
      EXPECT_EQ(robot.module, "CallM");
      ASSERT_EQ(robot.parts.size(), 2u);
      EXPECT_EQ(robot.parts[0].name, "triorb");
      EXPECT_EQ(robot.parts[0].module(), "TriOrb");
      EXPECT_EQ(robot.parts[0].prefix(), "");
      EXPECT_EQ(robot.parts[1].name, "ur5e");
      EXPECT_EQ(robot.parts[1].module(), "UR5e");
      EXPECT_EQ(robot.parts[1].prefix(), "ur5e_");
      for(const auto & part : robot.parts)
      {
        SCOPED_TRACE(part.name);
        EXPECT_EQ(static_cast<std::string>(part.config("robot_interface")("driver")),
                  static_cast<std::string>(entries("callm")("parts")(part.name)("robot_interface")("driver")));
      }
      continue;
    }

    ++flatFiles;
    for(const auto & robot : robots)
    {
      SCOPED_TRACE(robot.name);
      ASSERT_TRUE(entries.has(robot.name));
      EXPECT_EQ(robot.module, static_cast<std::string>(entries(robot.name)("module")));
      ASSERT_EQ(robot.parts.size(), 1u);
      const auto & part = robot.parts.front();
      EXPECT_EQ(part.name, robot.name);
      EXPECT_EQ(part.module(), robot.module);
      EXPECT_EQ(part.prefix(), "");
      EXPECT_EQ(static_cast<std::string>(part.config("robot_interface")("driver")),
                static_cast<std::string>(entries(robot.name)("robot_interface")("driver")));
    }
  }
  EXPECT_GE(flatFiles, 7u) << "The flat configurations in " << URI_MANAGER_ETC_DIR;
  EXPECT_GE(callmFiles, 3u) << "The CallM configurations in " << URI_MANAGER_ETC_DIR;
}

// ─── PartConfig: module and prefix live in `config` ─────────────────────────

namespace
{

/// A part's or flat entry's required settings, as YAML flow mapping content.
const std::string requiredSettings = "robot_interface: { driver: FakeDriver, ip: 127.0.0.1, port: 0 }";

/// readRobots() on `yaml`'s `Robots:`.
std::vector<robot_manager::RobotConfig> readRobotsOf(const std::string & yaml)
{
  const auto config = mc_rtc::Configuration::fromYAMLData(yaml);
  return robot_manager::readRobots(config("Robots"), 0.005);
}

/// The part `name` of `robot`; fails the test when there is none.
const robot_manager::PartConfig & partNamed(const robot_manager::RobotConfig & robot, const std::string & name)
{
  const auto it =
      std::find_if(robot.parts.begin(), robot.parts.end(), [&](const auto & part) { return part.name == name; });
  EXPECT_NE(it, robot.parts.end()) << robot.name << " has no part " << name;
  if(it == robot.parts.end()) throw std::runtime_error("no part " + name);
  return *it;
}

} // namespace

TEST(ReadRobots, PartsGetTheirPrefixWrittenIntoTheirConfig)
{
  std::vector<robot_manager::RobotConfig> robots;
  ASSERT_NO_THROW(robots = readRobotsOf(R"(
Robots:
  callm:
    module: CallM
    parts:
      base: { module: Base, prefix: "", )"
                                        + requiredSettings + R"( }
      arm: { module: Arm, )" + requiredSettings
                                        + R"( }
      tool: { module: Tool, prefix: gripper_, )"
                                        + requiredSettings + R"( }
)"));
  ASSERT_EQ(robots.size(), 1u);
  const auto & robot = robots.front();

  struct Expected
  {
    std::string part;
    std::string module;
    std::string prefix;
  };
  for(const auto & want :
      {Expected{"base", "Base", ""}, Expected{"arm", "Arm", "arm_"}, Expected{"tool", "Tool", "gripper_"}})
  {
    SCOPED_TRACE(want.part);
    const auto & part = partNamed(robot, want.part);
    SCOPED_TRACE(part.config.dump(true));
    ASSERT_TRUE(part.config.has("prefix")) << "readRobots did not write prefix into the part's config";
    EXPECT_EQ(static_cast<std::string>(part.config("prefix")), want.prefix);
    EXPECT_EQ(part.prefix(), want.prefix);
    ASSERT_TRUE(part.config.has("module"));
    EXPECT_EQ(static_cast<std::string>(part.config("module")), want.module);
    EXPECT_EQ(part.module(), want.module);
  }
}

TEST(ReadRobots, FlatEntryGetsAnEmptyPrefixInItsConfig)
{
  std::vector<robot_manager::RobotConfig> robots;
  ASSERT_NO_THROW(robots = readRobotsOf(R"(
Robots:
  ur5e:
    module: UR5e
    )" + requiredSettings + R"(
)"));
  ASSERT_EQ(robots.size(), 1u);
  ASSERT_EQ(robots.front().parts.size(), 1u);
  const auto & part = robots.front().parts.front();
  SCOPED_TRACE(part.config.dump(true));
  ASSERT_TRUE(part.config.has("prefix")) << "readRobots did not write prefix into the flat entry's config";
  EXPECT_EQ(static_cast<std::string>(part.config("prefix")), "");
  EXPECT_EQ(part.prefix(), "");
  EXPECT_EQ(static_cast<std::string>(part.config("module")), "UR5e");
  EXPECT_EQ(part.module(), "UR5e");
}

TEST(ReadRobots, PrefixGivenInAFlatEntryIsOverwrittenWithEmpty)
{
  std::vector<robot_manager::RobotConfig> robots;
  ASSERT_NO_THROW(robots = readRobotsOf(R"(
Robots:
  ur5e:
    module: UR5e
    prefix: left_
    )" + requiredSettings + R"(
)"));
  ASSERT_EQ(robots.size(), 1u);
  ASSERT_EQ(robots.front().parts.size(), 1u);
  const auto & part = robots.front().parts.front();
  SCOPED_TRACE(part.config.dump(true));
  ASSERT_TRUE(part.config.has("prefix"));
  EXPECT_EQ(static_cast<std::string>(part.config("prefix")), "");
  EXPECT_EQ(part.prefix(), "");
}

TEST(ReadRobots, FlatEntryWithBaseGetsAnEmptyPrefixInItsConfig)
{
  std::vector<robot_manager::RobotConfig> robots;
  ASSERT_NO_THROW(robots = readRobotsOf(R"(
Robots:
  ur5e_left:
    module: UR5e
    prefix: left_
    )" + requiredSettings + R"(
  ur5e_right:
    base: ur5e_left
    robot_interface: { driver: FakeDriver, ip: 127.0.0.2, port: 0 }
)"));
  ASSERT_EQ(robots.size(), 2u);
  for(const auto & robot : robots)
  {
    SCOPED_TRACE(robot.name);
    ASSERT_EQ(robot.parts.size(), 1u);
    const auto & part = robot.parts.front();
    SCOPED_TRACE(part.config.dump(true));
    EXPECT_EQ(part.module(), "UR5e");
    EXPECT_EQ(static_cast<std::string>(part.config("module")), "UR5e");
    ASSERT_TRUE(part.config.has("prefix"));
    EXPECT_EQ(part.prefix(), "") << "A prefix inherited through base: was not overwritten";
  }
}

TEST(PartConfig, AccessorsReadConfig)
{
  robot_manager::PartConfig part;
  part.name = "arm";
  part.config.add("module", "Arm");
  part.config.add("prefix", "left_");
  EXPECT_EQ(part.module(), "Arm");
  EXPECT_EQ(part.prefix(), "left_");

  part.config.add("prefix", "");
  EXPECT_EQ(part.prefix(), "");
}

TEST(PartConfig, AccessorsThrowWhenTheKeyIsMissing)
{
  robot_manager::PartConfig part;
  part.name = "arm";
  EXPECT_THROW(static_cast<void>(part.module()), mc_rtc::Configuration::Exception);
  EXPECT_THROW(static_cast<void>(part.prefix()), mc_rtc::Configuration::Exception);

  part.config.add("module", "Arm");
  EXPECT_EQ(part.module(), "Arm");
  EXPECT_THROW(static_cast<void>(part.prefix()), mc_rtc::Configuration::Exception) << "module present, prefix missing";

  robot_manager::PartConfig only_prefix;
  only_prefix.config.add("prefix", "");
  EXPECT_EQ(only_prefix.prefix(), "");
  EXPECT_THROW(static_cast<void>(only_prefix.module()), mc_rtc::Configuration::Exception)
      << "prefix present, module missing";
}
