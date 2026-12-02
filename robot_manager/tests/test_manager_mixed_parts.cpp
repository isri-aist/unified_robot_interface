// Parts of one robot in different control modes, and partial state, through
// the manager seam (spec: .scratch/multi-part-robots/spec.md, "Merging state",
// "Sensors" and "Splitting commands"; ADR 0006).
#include "manager_fixture.h"

#include <gtest/gtest.h>

#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace manager_test;

namespace
{

/// A two-part robot: a base (`prefix: ""`) and an arm under the default
/// prefix. Robot joints interleave the parts' joints, and the arm's module
/// order differs from the robot's.
//
//   Base module: (base_x, base_y). Arm module: (elbow, shoulder).
//   Robot: (base_x, <arm>_shoulder, base_y, <arm>_elbow).
struct MixedRobot
{
  std::string robot;
  std::string base;
  std::string arm;
};

PartOptions part(const std::string & module, std::optional<std::string> prefix, const std::string & mode)
{
  PartOptions options;
  options.module = module;
  options.prefix = std::move(prefix);
  options.mode = mode;
  return options;
}

/// Base and arm states with positions; velocities and torques as given (empty:
/// the part reports none).
MixedRobot addMixedRobot(ManagerRig & rig,
                         PartOptions base,
                         PartOptions arm,
                         const DriverState & base_state,
                         const DriverState & arm_state)
{
  MixedRobot r;
  r.base = rig.partName("base");
  r.arm = rig.partName("arm");
  base.state = base_state;
  arm.state = arm_state;

  auto & backend = rig.controller();
  backend.setJointNames(JointNamesOf::MODULE, "Base", {"base_x", "base_y"});
  backend.setJointNames(JointNamesOf::MODULE, "Arm", {"elbow", "shoulder"});
  r.robot = rig.addRobotWithParts("callm", "CallM", {{"base", base}, {"arm", arm}});
  backend.setJointNames(JointNamesOf::ROBOT, r.robot, {"base_x", r.arm + "_shoulder", "base_y", r.arm + "_elbow"});
  return r;
}

DriverState state(Joints q, Joints qd, Joints tau)
{
  DriverState s;
  s.q = std::move(q);
  s.qd = std::move(qd);
  s.tau = std::move(tau);
  return s;
}

const DriverState base_full = state({1.0, 2.0}, {0.1, 0.2}, {5.0, 6.0});
const DriverState arm_full = state({10.0, 20.0}, {0.3, 0.4}, {7.0, 8.0});
// In the robot's joint order (base_x, arm_shoulder, base_y, arm_elbow).
const Joints merged_q{1.0, 20.0, 2.0, 10.0};
const Joints merged_qd{0.1, 0.4, 0.2, 0.3};
const Joints merged_tau{5.0, 8.0, 6.0, 7.0};

/// Wait until the backend has had `n` merged positions for `robot`, so that
/// anything sent alongside them had its chance to arrive.
bool waitForStates(ManagerRig & rig, const std::string & robot, long n = 50)
{
  return waitFor([&] { return rig.controller().count("setEncoderValues", robot) >= n; });
}

} // namespace

TEST(ManagerMixedParts, EachPartGetsItsOwnJointsInItsOwnMode)
{
  ManagerRig rig;
  const auto r = addMixedRobot(rig, part("Base", std::string{}, "velocity"), part("Arm", std::nullopt, "position"),
                               base_full, arm_full);
  auto & backend = rig.controller();
  backend.setCommand(r.robot, ControlMode::VELOCITY, {0.5, -0.5, 0.6, -0.6});
  backend.setCommand(r.robot, ControlMode::POSITION, {100.0, 200.0, 300.0, 400.0});
  backend.setCommand(r.robot, ControlMode::TORQUE, {-1.0, -2.0, -3.0, -4.0});

  rig.startManager();

  EXPECT_TRUE(waitFor([&] { return rig.probe(r.base).received("speedJ", {0.5, 0.6}); }))
      << "The velocity-mode base never got its joints of the robot's velocity command";
  EXPECT_TRUE(waitFor([&] { return rig.probe(r.arm).received("servoJ", {400.0, 200.0}); }))
      << "The position-mode arm never got its joints of the robot's position command, in its module's order";
  EXPECT_EQ(rig.probe(r.base).count("servoJ"), 0) << "The velocity-mode base got a position command";
  EXPECT_EQ(rig.probe(r.base).count("tauJ"), 0);
  EXPECT_EQ(rig.probe(r.arm).count("speedJ"), 0) << "The position-mode arm got a velocity command";
  EXPECT_EQ(rig.probe(r.arm).count("tauJ"), 0);
}

TEST(ManagerMixedParts, VelocitiesAndTorquesReachTheBackendWhenEveryPartReportsThem)
{
  ManagerRig rig;
  const auto r = addMixedRobot(rig, part("Base", std::string{}, "velocity"), part("Arm", std::nullopt, "position"),
                               base_full, arm_full);

  rig.startManager();

  auto & backend = rig.controller();
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderValues", r.robot) == merged_q; }));
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderVelocities", r.robot) == merged_qd; }))
      << "The parts' velocities never reached the backend merged in the robot's joint order";
  EXPECT_TRUE(waitFor([&] { return backend.last("setJointTorques", r.robot) == merged_tau; }))
      << "The parts' torques never reached the backend merged in the robot's joint order";
}

TEST(ManagerMixedParts, VelocitiesAreNotSetWhenOnePartReportsNone)
{
  ManagerRig rig;
  const auto r = addMixedRobot(rig, part("Base", std::string{}, "velocity"), part("Arm", std::nullopt, "position"),
                               base_full, state({10.0, 20.0}, {}, {7.0, 8.0}));

  rig.startManager();

  auto & backend = rig.controller();
  ASSERT_TRUE(waitForStates(rig, r.robot)) << "The robot's merged positions never reached the backend";
  EXPECT_EQ(backend.last("setEncoderValues", r.robot), merged_q);
  EXPECT_EQ(backend.count("setEncoderVelocities", r.robot), 0)
      << "Velocities were set although the arm reports none (last: "
      << ::testing::PrintToString(backend.last("setEncoderVelocities", r.robot)) << ")";
  EXPECT_TRUE(waitFor([&] { return backend.last("setJointTorques", r.robot) == merged_tau; }))
      << "Torques, which every part reports, no longer reached the backend";
}

TEST(ManagerMixedParts, TorquesAreNotSetWhenOnePartReportsNone)
{
  ManagerRig rig;
  const auto r = addMixedRobot(rig, part("Base", std::string{}, "velocity"), part("Arm", std::nullopt, "position"),
                               state({1.0, 2.0}, {0.1, 0.2}, {}), arm_full);

  rig.startManager();

  auto & backend = rig.controller();
  ASSERT_TRUE(waitForStates(rig, r.robot)) << "The robot's merged positions never reached the backend";
  EXPECT_EQ(backend.last("setEncoderValues", r.robot), merged_q);
  EXPECT_EQ(backend.count("setJointTorques", r.robot), 0)
      << "Torques were set although the base reports none (last: "
      << ::testing::PrintToString(backend.last("setJointTorques", r.robot)) << ")";
  EXPECT_TRUE(waitFor([&] { return backend.last("setEncoderVelocities", r.robot) == merged_qd; }))
      << "Velocities, which every part reports, no longer reached the backend";
}

TEST(ManagerMixedParts, PartSensorsReachTheBackendUnderPrefixedNames)
{
  ManagerRig rig;
  auto base_state = base_full;
  robot_interface::IMUData base_imu;
  base_imu.orientation = {0.0, 1.0, 0.0, 0.0};
  base_imu.angularVelocity = {0.1, 0.2, 0.3};
  base_imu.linearAcceleration = {0.0, 0.0, 9.8};
  base_state.imus["Accelerometer"] = base_imu;

  auto arm_state = arm_full;
  robot_interface::IMUData arm_imu;
  arm_imu.orientation = {0.0, 0.0, 1.0, 0.0};
  arm_imu.angularVelocity = {1.1, 1.2, 1.3};
  arm_imu.linearAcceleration = {2.1, 2.2, 2.3};
  arm_state.imus["Accelerometer"] = arm_imu;
  robot_interface::WrenchData arm_wrench;
  arm_wrench.force = {1.0, 2.0, 3.0};
  arm_wrench.torque = {4.0, 5.0, 6.0};
  arm_state.force_sensors["EEForceSensor"] = arm_wrench;

  const auto r = addMixedRobot(rig, part("Base", std::string{}, "velocity"), part("Arm", std::nullopt, "position"),
                               base_state, arm_state);

  rig.startManager();

  auto & backend = rig.controller();
  const Joints arm_imu_values{0.0, 0.0, 1.0, 0.0, 1.1, 1.2, 1.3, 2.1, 2.2, 2.3};
  const Joints base_imu_values{0.0, 1.0, 0.0, 0.0, 0.1, 0.2, 0.3, 0.0, 0.0, 9.8};
  const Joints arm_wrench_values{1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
  EXPECT_TRUE(waitFor(
      [&] { return backend.lastSensor("setForceSensor", r.robot, r.arm + "_EEForceSensor") == arm_wrench_values; }))
      << "The arm's force sensor never reached the backend as '" << r.arm << "_EEForceSensor'";
  EXPECT_TRUE(
      waitFor([&] { return backend.lastSensor("setBodySensor", r.robot, r.arm + "_Accelerometer") == arm_imu_values; }))
      << "The arm's IMU never reached the backend as '" << r.arm << "_Accelerometer'";
  EXPECT_TRUE(waitFor([&] { return backend.lastSensor("setBodySensor", r.robot, "Accelerometer") == base_imu_values; }))
      << "The base's IMU (prefix: \"\") never reached the backend under its own name";

  ASSERT_TRUE(waitForStates(rig, r.robot));
  for(const auto & call : backend.stateCalls())
  {
    if(call.kind == "setForceSensor")
    {
      EXPECT_EQ(call.sensor, r.arm + "_EEForceSensor") << "A force sensor reached the backend unprefixed";
    }
    if(call.kind == "setBodySensor" && call.sensor == "Accelerometer")
    {
      EXPECT_EQ(call.values, base_imu_values) << "The arm's IMU reached the backend under the base's unprefixed name";
    }
  }
}

TEST(ManagerMixedParts, PartStateOfTheWrongLengthIsAnErrorNamingThePart)
{
  ManagerRig rig;
  // The arm's module has two joints; its driver reports three.
  const auto r = addMixedRobot(rig, part("Base", std::string{}, "velocity"), part("Arm", std::nullopt, "position"),
                               base_full, state({10.0, 20.0, 30.0}, {0.3, 0.4, 0.5}, {7.0, 8.0, 9.0}));
  auto & backend = rig.controller();
  backend.setCommand(r.robot, ControlMode::POSITION, {100.0, 200.0, 300.0, 400.0});

  testing::internal::CaptureStderr();
  std::optional<std::string> thrown;
  try
  {
    rig.startManager();
  }
  catch(const std::exception & e)
  {
    thrown = e.what();
  }
  bool stopped = thrown.has_value();
  if(!thrown) stopped = waitFor([&] { return !backend.isRunning(); });
  std::this_thread::sleep_for(100ms);
  const auto err = testing::internal::GetCapturedStderr();

  EXPECT_TRUE(stopped) << "The manager kept the controller running on a part's state of the wrong length";
  // The interfaces log their own messages naming themselves: look for a line
  // naming the part that is about its joints, size or length.
  const auto report = thrown.value_or("") + "\n" + err;
  const auto namesThePartsSize = [&]
  {
    std::istringstream lines(report);
    for(std::string line; std::getline(lines, line);)
    {
      if(line.find("'" + r.arm + "'") == std::string::npos) continue;
      for(const char * word : {"joint", "size", "length"})
      {
        if(line.find(word) != std::string::npos) return true;
      }
    }
    return false;
  };
  EXPECT_TRUE(namesThePartsSize()) << "No error names the part '" << r.arm << "' and its state's size. Reported:\n"
                                   << report;
  for(const auto & call : backend.stateCalls())
  {
    if(call.kind == "setEncoderValues" || call.kind == "initializeRobot")
    {
      EXPECT_EQ(call.values.size(), 4u) << "The backend got a " << call.kind << " of the wrong size";
    }
  }
  EXPECT_EQ(backend.runs, 0) << "The controller ran on a robot with a part of the wrong size";
}
