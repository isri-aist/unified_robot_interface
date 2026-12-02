// A failed part fails its robot, through the manager seam: a part whose init
// handshake fails drops its whole robot, and losing any part while running
// stops the controller (spec: .scratch/multi-part-robots/spec.md, ticket 08).
#include "manager_fixture.h"

#include <gtest/gtest.h>

#include <sstream>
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

/// A two-part robot: a base (`prefix: ""`) and an arm (default prefix).
struct TwoPartRobot
{
  std::string robot;
  std::string base;
  std::string arm;

  // Robot: (base_x, <arm>_elbow, base_y).
  Joints command{100.0, 200.0, 300.0};
  Joints base_command{100.0, 300.0};
  Joints arm_command{200.0};
};

/// Add a two-part robot; `arm_fails` makes the arm's driver factory throw, so
/// the arm fails its init handshake.
TwoPartRobot addTwoPartRobot(ManagerRig & rig, bool arm_fails)
{
  TwoPartRobot r;
  r.base = rig.partName("base");
  r.arm = rig.partName("arm");

  PartOptions base;
  base.module = "Base";
  base.prefix = "";
  base.state = stateOf({1.0, 2.0});
  PartOptions arm;
  arm.module = "Arm";
  arm.state = stateOf({10.0});
  arm.driver_fails = arm_fails;

  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x", "base_y"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"elbow"});
  r.robot = rig.addRobotWithParts("callm", "CallM", {{"base", base}, {"arm", arm}});
  backend.setJointNames(JointNamesOf::ROBOT, r.robot, {"base_x", r.arm + "_elbow", "base_y"});
  backend.setCommand(r.robot, ControlMode::POSITION, r.command);
  return r;
}

} // namespace

TEST(ManagerPartFailure, PartFailingItsHandshakeDropsItsRobotAndTheFleetRuns)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig, /* arm_fails = */ true);
  DriverState flat_state;
  flat_state.q = {0.4, -0.5, 0.6};
  RobotOptions flat_options;
  flat_options.state = flat_state;
  const auto flat = rig.addRobot("ur", flat_options);
  const Joints flat_command{7.0, 8.0, 9.0};
  rig.controller().setCommand(flat, ControlMode::POSITION, flat_command);

  rig.startManager();

  auto & backend = rig.controller();
  EXPECT_TRUE(waitFor([&] { return backend.runs > 0; }))
      << "The controller never ran: the robot with a failed part was not dropped";
  EXPECT_TRUE(waitFor([&] { return rig.probe(flat).received("servoJ", flat_command); }))
      << "The healthy robot was not driven";
  EXPECT_EQ(backend.last("initializeRobot", flat), flat_state.q);

  // Give the dropped robot's remaining part time to be (wrongly) driven.
  std::this_thread::sleep_for(300ms);
  EXPECT_FALSE(rig.probe(r.base).received("servoJ", r.base_command))
      << "The failed robot's other part was driven: half a robot ran";
  for(const auto & call : backend.stateCalls())
  {
    EXPECT_NE(call.robot, r.robot) << "The backend got a " << call.kind << " call for the dropped robot";
  }
  for(const auto & [robot, mode] : backend.commandQueries())
  {
    EXPECT_NE(robot, r.robot) << "The backend was asked the command of the dropped robot";
  }
}

TEST(ManagerPartFailure, OnlyRobotWithAFailedPartStopsTheManager)
{
  ManagerRig rig;
  addTwoPartRobot(rig, /* arm_fails = */ true);

  try
  {
    rig.startManager();
    ADD_FAILURE() << "The manager started with only half a robot";
  }
  catch(const std::runtime_error & e)
  {
    EXPECT_NE(std::string{e.what()}.find("No robot_interface responded"), std::string::npos)
        << "Unexpected error: " << e.what();
  }
}

TEST(ManagerPartFailure, LosingOnePartStopsTheControllerNamingThePart)
{
  ManagerRig rig;
  const auto r = addTwoPartRobot(rig, /* arm_fails = */ false);
  rig.startManager();
  ASSERT_TRUE(waitFor([&] { return rig.probe(r.arm).received("servoJ", r.arm_command); }));
  ASSERT_TRUE(waitFor([&] { return rig.probe(r.base).received("servoJ", r.base_command); }));
  ASSERT_TRUE(rig.controller().isRunning());
  ASSERT_EQ(rig.controller().stops, 0);

  testing::internal::CaptureStderr();
  rig.interface(r.arm).stop();
  const bool stopped = waitFor([&] { return !rig.controller().isRunning(); });
  // Let the error reach stderr after the stop.
  std::this_thread::sleep_for(100ms);
  const auto err = testing::internal::GetCapturedStderr();

  EXPECT_TRUE(stopped) << "The controller kept running after losing a part";
  EXPECT_GE(rig.controller().stops, 1);

  bool named = false;
  std::istringstream lines(err);
  for(std::string line; std::getline(lines, line);)
  {
    if(line.find("[RobotManager]") != std::string::npos && line.find(r.arm) != std::string::npos) named = true;
  }
  EXPECT_TRUE(named) << "No manager error named the lost part '" << r.arm << "'. stderr:\n" << err;
}
