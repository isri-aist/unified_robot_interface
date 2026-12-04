// The manager built in-process from a configuration and a fake controller
// backend, with one flat robot: today's behaviour, through the manager seam.
#include "manager_fixture.h"

#include <gtest/gtest.h>

#include <functional>
#include <memory>
#include <stdexcept>

using namespace manager_test;

namespace
{

const Joints command = {1.0, 2.0, 3.0};

RobotOptions options(const std::function<void(RobotOptions &)> & edit)
{
  RobotOptions o;
  edit(o);
  return o;
}

// Run a flat robot in `mode` and check that the backend's command for that
// mode reaches the driver as `driver_call`.
void expectCommandReachesDriver(const std::string & mode, ControlMode control_mode, const std::string & driver_call)
{
  ManagerRig rig;
  const auto arm = rig.addRobot("arm", options([&](RobotOptions & o) { o.mode = mode; }));
  rig.controller().setCommand(arm, control_mode, command);

  rig.startManager();

  EXPECT_TRUE(waitFor([&] { return rig.probe(arm).received(driver_call, command); }))
      << "The driver never got " << driver_call << " with the backend's command";
}

} // namespace

TEST(ManagerConstruction, NullBackendThrows)
{
  ManagerRig rig;
  rig.addRobot("arm", options([](RobotOptions & o) { o.start_interface = false; }));
  std::atomic<bool> interrupt{false};

  EXPECT_THROW(robot_manager::RobotManager(rig.config(), nullptr, interrupt), std::invalid_argument);
}

TEST(ManagerFlatRobot, StartsTheBackend)
{
  ManagerRig rig;
  rig.addRobot("arm");

  rig.startManager();

  EXPECT_EQ(rig.controller().initialize_robots_calls, 1);
  EXPECT_GE(rig.controller().starts, 1);
  EXPECT_TRUE(rig.controller().isRunning());
  EXPECT_EQ(&rig.manager().controller(), &rig.controller());
}

TEST(ManagerFlatRobot, DriverStateReachesBackend)
{
  ManagerRig rig;
  DriverState state;
  state.q = {0.4, -0.5, 0.6};
  state.qd = {0.07, 0.08, -0.09};
  state.tau = {4.0, -5.0, 6.0};
  const auto arm = rig.addRobot("arm", options([&](RobotOptions & o) { o.state = state; }));

  rig.startManager();

  auto & backend = rig.controller();
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderValues", arm) == state.q; }));
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderVelocities", arm) == state.qd; }));
  EXPECT_TRUE(waitFor([&] { return backend.last("setJointTorques", arm) == state.tau; }));
  EXPECT_EQ(backend.count("initializeRobot", arm), 1);
  EXPECT_EQ(backend.last("initializeRobot", arm), state.q);
  EXPECT_TRUE(waitFor([&] { return backend.runs > 0; })) << "The backend never ran once the robot was initialized";
}

TEST(ManagerFlatRobot, DriverIsTheConfiguredOne)
{
  ManagerRig rig;
  const auto arm = rig.addRobot("arm", options([](RobotOptions & o) { o.driver = "SomeFakeDriver"; }));

  rig.startManager();

  EXPECT_EQ(rig.probe(arm).driverName(), "SomeFakeDriver");
}

TEST(ManagerFlatRobot, PositionCommandReachesDriver)
{
  expectCommandReachesDriver("position", ControlMode::POSITION, "servoJ");
}

TEST(ManagerFlatRobot, VelocityCommandReachesDriver)
{
  expectCommandReachesDriver("velocity", ControlMode::VELOCITY, "speedJ");
}

TEST(ManagerFlatRobot, TorqueCommandReachesDriver)
{
  expectCommandReachesDriver("torque", ControlMode::TORQUE, "tauJ");
}

TEST(ManagerFlatRobot, LosingTheLinkStopsTheController)
{
  ManagerRig rig;
  const auto arm = rig.addRobot("arm");
  rig.controller().setCommand(arm, ControlMode::POSITION, command);
  rig.startManager();
  ASSERT_TRUE(waitFor([&] { return rig.probe(arm).received("servoJ", command); }));
  ASSERT_TRUE(rig.controller().isRunning());
  ASSERT_EQ(rig.controller().stops, 0);

  rig.interface(arm).stop();

  EXPECT_TRUE(waitFor([&] { return !rig.controller().isRunning(); })) << "The controller kept running";
  EXPECT_GE(rig.controller().stops, 1);
}
