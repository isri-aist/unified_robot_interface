// A part without an interface drops its robot, time-step errors name the
// part, and velocities are passed only when every part reports them.
#include "manager_fixture.h"

#include <robot_interface/RobotParts.h>

#include <gtest/gtest.h>

#include <chrono>
#include <exception>
#include <optional>
#include <string>
#include <thread>
#include <vector>

using namespace manager_test;

namespace
{

DriverState stateOf(const Joints & q)
{
  DriverState state;
  state.q = q;
  state.qd = Joints(q.size(), 0.0);
  state.tau = Joints(q.size(), 0.0);
  return state;
}

/// An interface type RobotInterfaceFactory does not know.
const std::string unknown_interface = "no_such_interface";

/// A two-part robot: a base (`prefix: ""`) and an arm (default prefix).
struct TwoPartRobot
{
  std::string robot;
  std::string base;
  std::string arm;

  // Robot: (base_x, <arm>_elbow, base_y).
  Joints command{100.0, 200.0, 300.0};
  Joints base_command{100.0, 300.0};
};

TwoPartRobot addTwoPartRobot(ManagerRig & rig, PartOptions base = {}, PartOptions arm = {})
{
  TwoPartRobot r;
  r.base = rig.partName("base");
  r.arm = rig.partName("arm");

  base.module = "Base";
  base.prefix = "";
  base.state = stateOf({1.0, 2.0});
  arm.module = "Arm";
  arm.state = stateOf({10.0});

  auto & backend = rig.controller();
  backend.setModuleJointNames("Base", {"base_x", "base_y"});
  backend.setModuleJointNames("Arm", {"elbow"});
  r.robot = rig.addRobotWithParts("callm", "CallM", {{"base", base}, {"arm", arm}});
  backend.setRobotJointNames(r.robot, {"base_x", r.arm + "_elbow", "base_y"});
  backend.setCommand(r.robot, ControlMode::POSITION, r.command);
  return r;
}

/// Make the manager unable to build `part`'s interface.
void breakInterfaceOf(ManagerRig & rig, const std::string & robot, const std::string & part)
{
  auto entry = rig.config()("Robots")(robot);
  auto settings = part == robot ? entry : entry("parts")(part);
  settings.add("interface", unknown_interface);
}

/// Whether `what` contains `text`, as a gtest assertion.
testing::AssertionResult mentions(const std::string & what, const std::string & text)
{
  if(what.find(text) != std::string::npos) return testing::AssertionSuccess();
  return testing::AssertionFailure() << "The error does not mention '" << text << "': " << what;
}

/// Start the manager, expecting it to refuse; returns its error.
std::optional<std::string> startupError(ManagerRig & rig)
{
  try
  {
    rig.startManager();
  }
  catch(const std::exception & e)
  {
    return std::string{e.what()};
  }
  return std::nullopt;
}

} // namespace

// ─── A part without an interface fails its robot ─────────────────────────────

TEST(ManagerFixRound, PartWithoutAnInterfaceDropsItsRobotAndTheFleetRuns)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig);
  breakInterfaceOf(rig, r.robot, r.arm);
  DriverState flat_state;
  flat_state.q = {0.4, -0.5, 0.6};
  RobotOptions flat_options;
  flat_options.state = flat_state;
  const auto flat = rig.addRobot("ur", flat_options);
  const Joints flat_command{7.0, 8.0, 9.0};
  rig.controller().setCommand(flat, ControlMode::POSITION, flat_command);

  rig.startManager();

  auto & backend = rig.controller();
  EXPECT_TRUE(waitFor([&] { return backend.runs > 0; })) << "The controller never ran";
  EXPECT_TRUE(waitFor([&] { return rig.probe(flat).received("servoJ", flat_command); }))
      << "The healthy robot was not driven";
  EXPECT_EQ(backend.last("initializeRobot", flat), flat_state.q);

  // Give the dropped robot's remaining part time to be (wrongly) driven.
  std::this_thread::sleep_for(300ms);
  EXPECT_FALSE(rig.probe(r.base).received("servoJ", r.base_command))
      << "The other part of the robot whose arm has no interface was driven: half a robot ran";
  for(const auto & call : backend.stateCalls())
  {
    EXPECT_NE(call.robot, r.robot) << "The backend got a " << call.kind << " call for the dropped robot";
  }
  for(const auto & [robot, mode] : backend.commandQueries())
  {
    EXPECT_NE(robot, r.robot) << "The backend was asked the command of the dropped robot";
  }
}

TEST(ManagerFixRound, OnlyRobotWithAPartWithoutAnInterfaceStopsTheManager)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig);
  breakInterfaceOf(rig, r.robot, r.arm);

  const auto error = startupError(rig);
  ASSERT_TRUE(error) << "The manager started with only half a robot";
  EXPECT_TRUE(mentions(*error, "No robot_interface responded"));
}

TEST(ManagerFixRound, LoneFlatRobotWithoutAnInterfaceStopsTheManager)
{
  ManagerRig rig;
  const auto flat = rig.addRobot("ur");
  breakInterfaceOf(rig, flat, flat);

  const auto error = startupError(rig);
  ASSERT_TRUE(error) << "The manager started without any robot";
  EXPECT_TRUE(mentions(*error, "No robot_interface responded"));
}

TEST(ManagerFixRound, FlatRobotWithoutAnInterfaceIsDroppedAndTheFleetRuns)
{
  ManagerRig rig;
  const auto broken = rig.addRobot("broken");
  breakInterfaceOf(rig, broken, broken);
  const auto healthy = rig.addRobot("ur");
  const Joints command{7.0, 8.0, 9.0};
  rig.controller().setCommand(healthy, ControlMode::POSITION, command);

  rig.startManager();

  EXPECT_TRUE(waitFor([&] { return rig.probe(healthy).received("servoJ", command); }))
      << "The healthy robot was not driven";
  std::this_thread::sleep_for(300ms);
  for(const auto & [robot, mode] : rig.controller().commandQueries())
  {
    EXPECT_NE(robot, broken) << "The backend was asked the command of the robot without an interface";
  }
}

// ─── Time-step checks name the part and its robot ────────────────────────────

TEST(ManagerFixRound, PartSlowerThanTheControllerIsRefusedNamingPartAndRobot)
{
  ManagerRig rig(0.005);
  PartOptions arm;
  arm.time_step = 0.01; // The controller would run faster than the arm.
  const auto r = addTwoPartRobot(rig, {}, arm);

  const auto error = startupError(rig);
  ASSERT_TRUE(error) << "The manager started with a part slower than the controller";
  EXPECT_TRUE(mentions(*error, "faster"));
  EXPECT_TRUE(mentions(*error, r.arm));
  EXPECT_TRUE(mentions(*error, r.robot));
}

TEST(ManagerFixRound, PartTimeStepNotDividingTheControllersIsRefusedNamingPartAndRobot)
{
  ManagerRig rig(0.005);
  PartOptions arm;
  arm.time_step = 0.003; // 5 ms is not a multiple of 3 ms.
  const auto r = addTwoPartRobot(rig, {}, arm);

  const auto error = startupError(rig);
  ASSERT_TRUE(error) << "The manager started with a part whose time step does not divide the controller's";
  EXPECT_TRUE(mentions(*error, "multiple"));
  EXPECT_TRUE(mentions(*error, r.arm));
  EXPECT_TRUE(mentions(*error, r.robot));
}

TEST(ManagerFixRound, FlatRobotSlowerThanTheControllerIsRefusedNamingTheRobot)
{
  ManagerRig rig(0.005);
  const auto flat = rig.addRobot("ur");
  rig.config()("Robots")(flat)("controller").add("time_step", 0.01);

  const auto error = startupError(rig);
  ASSERT_TRUE(error) << "The manager started with a robot slower than the controller";
  EXPECT_TRUE(mentions(*error, "faster"));
  EXPECT_TRUE(mentions(*error, flat));
}

TEST(ManagerFixRound, FlatRobotTimeStepNotDividingTheControllersIsRefusedNamingTheRobot)
{
  ManagerRig rig(0.005);
  const auto flat = rig.addRobot("ur");
  rig.config()("Robots")(flat)("controller").add("time_step", 0.003);

  const auto error = startupError(rig);
  ASSERT_TRUE(error) << "The manager started with a robot whose time step does not divide the controller's";
  EXPECT_TRUE(mentions(*error, "multiple"));
  EXPECT_TRUE(mentions(*error, flat));
}

// ─── Velocities only when every part reports them, cycle by cycle ────────────

namespace
{

robot_comm::State partState(Joints q, Joints qd)
{
  robot_comm::State state;
  state.position = std::move(q);
  state.velocity = std::move(qd);
  state.torque = Joints(state.position.size(), 0.0);
  return state;
}

} // namespace

TEST(RobotPartsVelocities, VelocitiesReachTheBackendOnlyInCyclesWhereEveryPartReportsThem)
{
  FakeController backend;
  backend.setModuleJointNames("Base", {"base_x", "base_y"});
  backend.setModuleJointNames("Arm", {"elbow"});
  backend.setRobotJointNames("callm", {"base_x", "arm_elbow", "base_y"});

  const auto config = mc_rtc::Configuration::fromYAMLData(R"(
callm:
  module: CallM
  parts:
    base: { module: Base, prefix: "", robot_interface: { driver: FakeDriver, ip: 127.0.0.1, port: 0 } }
    arm: { module: Arm, robot_interface: { driver: FakeDriver, ip: 127.0.0.1, port: 0 } }
)");
  const auto robots = robot_manager::readRobots(config, 0.005);
  ASSERT_EQ(robots.size(), 1u);
  robot_manager::RobotParts robot(robots.front(), backend);

  const auto velocityCalls = [&] { return backend.count("setEncoderVelocities", "callm"); };
  const auto encoderCalls = [&] { return backend.count("setEncoderValues", "callm"); };

  // Cycle 1: both parts report velocities.
  robot.setState("base", partState({1.0, 2.0}, {0.1, 0.2}));
  robot.setState("arm", partState({10.0}, {1.0}));
  robot.updateSensors(backend);
  ASSERT_EQ(encoderCalls(), 1);
  EXPECT_EQ(velocityCalls(), 1) << "Every part reported velocities, yet none reached the backend";
  EXPECT_EQ(backend.last("setEncoderVelocities", "callm"), (Joints{0.1, 1.0, 0.2}));

  // Cycle 2: the arm's next message has no velocities.
  robot.setState("base", partState({1.1, 2.1}, {0.3, 0.4}));
  robot.setState("arm", partState({10.1}, {}));
  robot.updateSensors(backend);
  EXPECT_EQ(encoderCalls(), 2);
  EXPECT_EQ(velocityCalls(), 1) << "Velocities reached the backend although the arm's latest state had none";

  // Cycle 3: only the base sends a new state; the arm's latest still has none.
  robot.setState("base", partState({1.2, 2.2}, {0.5, 0.6}));
  robot.updateSensors(backend);
  EXPECT_EQ(velocityCalls(), 1)
      << "Velocities reached the backend from an arm state older than its latest, which had none";

  // Cycle 4: the arm reports velocities again.
  robot.setState("arm", partState({10.2}, {2.0}));
  robot.updateSensors(backend);
  EXPECT_EQ(velocityCalls(), 2) << "Velocities did not come back once every part reported them again";
  EXPECT_EQ(backend.last("setEncoderVelocities", "callm"), (Joints{0.5, 2.0, 0.6}));

  // Cycle 5: now the base drops them.
  robot.setState("base", partState({1.3, 2.3}, {}));
  robot.updateSensors(backend);
  EXPECT_EQ(velocityCalls(), 2) << "Velocities reached the backend although the base's latest state had none";
  EXPECT_EQ(encoderCalls(), 5);
}

// ─── The main loop ticks at the smallest time step ──────────────────────────

namespace
{

/// Number of controller runs during `window`, once the controller runs.
int runsDuring(ManagerRig & rig, std::chrono::milliseconds window)
{
  auto & backend = rig.controller();
  if(!waitFor([&] { return backend.runs > 0; })) return -1;
  const int before = backend.runs;
  std::this_thread::sleep_for(window);
  return backend.runs - before;
}

/// Run a two-part robot whose base and arm have the given time steps, with
/// the controller at 4 ms, and expect the controller to run every 4 ms.
void expectControllerRate(double base_time_step, double arm_time_step)
{
  ManagerRig rig(0.004);
  PartOptions base;
  base.time_step = base_time_step;
  PartOptions arm;
  arm.time_step = arm_time_step;
  addTwoPartRobot(rig, base, arm);
  rig.startManager();

  const auto window = std::chrono::milliseconds(400);
  const int runs = runsDuring(rig, window);
  ASSERT_GE(runs, 0) << "The controller never ran";
  // 100 runs expected; a loop ticking at the slow part's period gives 50.
  EXPECT_GE(runs, 75) << "The controller ran " << runs << " times in 400 ms instead of about 100";
}

} // namespace

TEST(ManagerLoopPeriod, ControllerKeepsItsRateWhenTheBaseIsTheFastPart)
{
  expectControllerRate(0.002, 0.004);
}

TEST(ManagerLoopPeriod, ControllerKeepsItsRateWhenTheArmIsTheFastPart)
{
  expectControllerRate(0.004, 0.002);
}
