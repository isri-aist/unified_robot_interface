// RobotInterfaceBase::isInitialized() follows the part's robot by default.
#include "manager_fixture.h"

#include <robot_interface/RobotInterfaceBase.h>
#include <robot_interface/RobotParts.h>

#include <gtest/gtest.h>

using namespace manager_test;

namespace
{

/// A custom interface that does not override isInitialized().
class BareInterface : public robot_manager::RobotInterfaceBase
{
public:
  BareInterface(const std::string & name, const mc_rtc::Configuration & config) : RobotInterfaceBase(name, config, 1) {}

  void init() override {}
  void reset() override {}
  void stop() override {}
  void updateSensors(robot_controller::Controller &) override {}
  void updateControl(robot_controller::Controller &) override {}
};

robot_comm::State positions(Joints q)
{
  robot_comm::State state;
  state.position = std::move(q);
  return state;
}

} // namespace

TEST(InterfaceInitialized, InterfaceWithoutOverrideIsInitializedOnlyOnceItsRobotIs)
{
  FakeController backend;
  backend.setModuleJointNames("Base", {"base_x"});
  backend.setModuleJointNames("Arm", {"elbow"});
  backend.setRobotJointNames("callm", {"base_x", "arm_elbow"});

  const auto config = mc_rtc::Configuration::fromYAMLData(R"(
callm:
  module: CallM
  parts:
    base: { module: Base, prefix: "", robot_interface: { driver: FakeDriver, ip: 127.0.0.1, port: 0 } }
    arm: { module: Arm, robot_interface: { driver: FakeDriver, ip: 127.0.0.1, port: 0 } }
)");
  const auto robots = robot_manager::readRobots(config, 0.005);
  ASSERT_EQ(robots.size(), 1u);
  const auto & parts = robots.front().parts;
  ASSERT_EQ(parts.size(), 2u);
  robot_manager::RobotParts robot(robots.front(), backend);

  BareInterface base(parts[0].name, parts[0].config);
  EXPECT_FALSE(base.isInitialized()) << "An interface with no robot set counts as initialized";

  base.setRobot(robot);
  EXPECT_FALSE(base.isInitialized()) << "An interface counts as initialized before any part sent a state";

  robot.setState("base", positions({1.0}));
  robot.updateSensors(backend);
  EXPECT_FALSE(base.isInitialized()) << "An interface counts as initialized while another part of its robot has "
                                        "sent no state";

  robot.setState("arm", positions({2.0}));
  robot.updateSensors(backend);
  ASSERT_TRUE(robot.isInitialized());
  EXPECT_TRUE(base.isInitialized()) << "An interface does not follow its robot once the robot is initialized";
}
