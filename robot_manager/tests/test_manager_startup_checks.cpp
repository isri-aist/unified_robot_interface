// Startup checks: the manager refuses to start when `Robots:` does not
// describe the controller's robots correctly, with an error naming the robot,
// the part and the joint or key involved (spec:
// .scratch/multi-part-robots/spec.md, ticket 06).
//
// Checks that need the controller's joint names go through the manager seam;
// pure configuration errors go through readRobots(), which the manager uses
// to read `Robots:`.
#include "manager_fixture.h"

#include <robot_interface/RobotParts.h>

#include <mc_rtc/Configuration.h>

#include <gtest/gtest.h>

#include <algorithm>
#include <exception>
#include <optional>
#include <string>
#include <vector>

using namespace manager_test;

namespace
{

/// Whether `what` names every one of `names`, as a gtest assertion.
testing::AssertionResult names(const std::string & what, const std::vector<std::string> & expected)
{
  for(const auto & name : expected)
  {
    if(what.find(name) == std::string::npos)
    {
      return testing::AssertionFailure() << "The error does not name '" << name << "': " << what;
    }
  }
  return testing::AssertionSuccess();
}

/// Start the manager and expect it to refuse, with an error naming `expected`.
void expectManagerRefuses(ManagerRig & rig, const std::vector<std::string> & expected)
{
  try
  {
    rig.startManager();
  }
  catch(const std::exception & e)
  {
    EXPECT_TRUE(names(e.what(), expected));
    return;
  }
  ADD_FAILURE() << "The manager started";
}

/// Read `yaml`'s `Robots:` and expect readRobots() to refuse, with an error
/// naming `expected`.
void expectReadRefuses(const std::string & yaml, const std::vector<std::string> & expected)
{
  const auto config = mc_rtc::Configuration::fromYAMLData(yaml);
  try
  {
    robot_manager::readRobots(config("Robots"), 0.005);
  }
  catch(const std::exception & e)
  {
    EXPECT_TRUE(names(e.what(), expected));
    return;
  }
  ADD_FAILURE() << "readRobots accepted the configuration";
}

PartOptions partOf(const std::string & module, std::optional<std::string> prefix, size_t joints)
{
  PartOptions options;
  options.module = module;
  options.prefix = std::move(prefix);
  options.state.q = Joints(joints, 0.0);
  options.state.qd = Joints(joints, 0.0);
  options.state.tau = Joints(joints, 0.0);
  return options;
}

} // namespace

// ─── Joint ownership (through the manager) ───────────────────────────────────

TEST(ManagerStartupChecks, RobotJointOwnedByNoPartIsRefused)
{
  ManagerRig rig;
  const auto arm = rig.partName("arm");
  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"elbow"});
  const auto robot = rig.addRobotWithParts("callm", "CallM",
                                           {{"base", partOf("Base", std::string{}, 1)}, {"arm", partOf("Arm", {}, 1)}});
  backend.setJointNames(JointNamesOf::ROBOT, robot, {"base_x", "orphan_joint", arm + "_elbow"});

  expectManagerRefuses(rig, {robot, "orphan_joint"});
}

TEST(ManagerStartupChecks, JointOwnedByTwoPartsIsRefused)
{
  ManagerRig rig;
  const auto base = rig.partName("base");
  const auto tower = rig.partName("tower");
  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x", "shared_joint"});
  backend.setJointNames(JointNamesOf::MODULE, "Tower", {"shared_joint", "lift"});
  const auto robot = rig.addRobotWithParts(
      "callm", "CallM", {{"base", partOf("Base", std::string{}, 2)}, {"tower", partOf("Tower", std::string{}, 2)}});
  backend.setJointNames(JointNamesOf::ROBOT, robot, {"base_x", "shared_joint", "lift"});

  expectManagerRefuses(rig, {robot, base, tower, "shared_joint"});
}

TEST(ManagerStartupChecks, PartModuleJointMissingFromRobotIsRefused)
{
  ManagerRig rig;
  const auto arm = rig.partName("arm");
  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"elbow", "missing_wrist"});
  const auto robot = rig.addRobotWithParts("callm", "CallM",
                                           {{"base", partOf("Base", std::string{}, 1)}, {"arm", partOf("Arm", {}, 2)}});
  backend.setJointNames(JointNamesOf::ROBOT, robot, {"base_x", arm + "_elbow"});

  expectManagerRefuses(rig, {robot, arm, "missing_wrist"});
}

TEST(ManagerStartupChecks, RobotTheControllerDoesNotHaveIsRefused)
{
  ManagerRig rig;
  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"elbow"});
  // No robot joint names: the controller has no robot of that name.
  const auto robot = rig.addRobotWithParts("callm", "CallM",
                                           {{"base", partOf("Base", std::string{}, 1)}, {"arm", partOf("Arm", {}, 1)}});

  expectManagerRefuses(rig, {robot});
}

TEST(ManagerStartupChecks, FlatRobotTheControllerDoesNotHaveIsRefused)
{
  ManagerRig rig;
  RobotOptions options;
  // A module the backend knows nothing of: addRobot() then gives the
  // controller no robot of that name either.
  options.module = "NotLoaded";
  const auto robot = rig.addRobot("ur", options);

  expectManagerRefuses(rig, {robot});
}

// ─── Configuration errors (through readRobots) ───────────────────────────────

namespace
{

/// A part's or flat entry's required settings, as YAML flow mapping content.
const std::string required = "robot_interface: { driver: FakeDriver, ip: 127.0.0.1, port: 0 }";

} // namespace

TEST(ManagerStartupChecks, DuplicatePartNameAcrossRobotsIsRefused)
{
  expectReadRefuses(R"(
Robots:
  first_robot:
    module: First
    parts:
      shared_part: { module: Arm, )"
                        + required + R"( }
      first_base: { module: Base, prefix: "", )"
                        + required + R"( }
  second_robot:
    module: Second
    parts:
      shared_part: { module: Arm, )"
                        + required + R"( }
      second_base: { module: Base, prefix: "", )"
                        + required + R"( }
)",
                    {"shared_part"});
}

TEST(ManagerStartupChecks, PartNamedLikeAFlatRobotIsRefused)
{
  expectReadRefuses(R"(
Robots:
  ur5e:
    module: UR5e
    )" + required + R"(
  callm:
    module: CallM
    parts:
      triorb: { module: triorb, prefix: "", )"
                        + required + R"( }
      ur5e: { module: UR5e, )"
                        + required + R"( }
)",
                    {"ur5e"});
}

TEST(ManagerStartupChecks, BaseOnRobotWithPartsIsRefused)
{
  expectReadRefuses(R"(
Robots:
  other:
    module: UR5e
    )" + required + R"(
  callm:
    base: other
    module: CallM
    parts:
      triorb: { module: triorb, prefix: "", )"
                        + required + R"( }
      arm: { module: UR5e, )"
                        + required + R"( }
)",
                    {"callm", "base"});
}

TEST(ManagerStartupChecks, BaseInsidePartIsRefused)
{
  expectReadRefuses(R"(
Robots:
  other:
    module: UR5e
    )" + required + R"(
  callm:
    module: CallM
    parts:
      triorb: { module: triorb, prefix: "", )"
                        + required + R"( }
      arm: { base: other, module: UR5e, )"
                        + required + R"( }
)",
                    {"callm", "arm", "base"});
}

TEST(ManagerStartupChecks, BaseOnFlatEntriesStillWorks)
{
  const auto config = mc_rtc::Configuration::fromYAMLData(R"(
Robots:
  ur5e_left:
    module: UR5e
    controller: { mode: velocity }
    robot_interface: { driver: RobotDriverRTDE, ip: 192.168.1.2, port: 0 }
  ur5e_right:
    base: ur5e_left
    robot_interface: { driver: RobotDriverRTDE, ip: 192.168.1.3, port: 0 }
)");

  std::vector<robot_manager::RobotConfig> robots;
  ASSERT_NO_THROW(robots = robot_manager::readRobots(config("Robots"), 0.005));
  ASSERT_EQ(robots.size(), 2u);
  const auto right = std::find_if(robots.begin(), robots.end(), [](const auto & r) { return r.name == "ur5e_right"; });
  ASSERT_NE(right, robots.end());
  EXPECT_EQ(right->module, "UR5e") << "ur5e_right did not inherit its module from its base";
  ASSERT_EQ(right->parts.size(), 1u);
  const auto & part = right->parts.front();
  EXPECT_EQ(part.name, "ur5e_right");
  EXPECT_EQ(part.module(), "UR5e");
  EXPECT_EQ(part.prefix(), "");
  EXPECT_EQ(static_cast<std::string>(part.config("controller")("mode")), "velocity")
      << "ur5e_right did not inherit its control mode from its base";
  EXPECT_EQ(static_cast<std::string>(part.config("robot_interface")("ip")), "192.168.1.3")
      << "ur5e_right's own address did not override its base's";
}
