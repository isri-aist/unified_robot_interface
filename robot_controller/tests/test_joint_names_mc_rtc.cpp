#include <robot_controller/mc_rtc/ControllerMcRtc.h>

#include <mc_rbdyn/RobotLoader.h>

#include <gtest/gtest.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using robot_controller::ControllerMcRtc;

namespace
{

constexpr const char * kConfig = R"(
MainRobot: JVRC1
Enabled: Posture
Timestep: 0.005
# Keep autoloaded plugins (e.g. ROS) out of the test process.
ClearGlobalPluginPath: true
)";

class JointNamesMcRtc : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    controller_ = std::make_unique<ControllerMcRtc>(kConfig);
  }

  static void TearDownTestSuite()
  {
    controller_.reset();
  }

  static std::vector<std::string> jvrc1ModuleOrder()
  {
    return mc_rbdyn::RobotLoader::get_robot_module("JVRC1")->ref_joint_order();
  }

  static std::unique_ptr<ControllerMcRtc> controller_;
};

std::unique_ptr<ControllerMcRtc> JointNamesMcRtc::controller_;

// Calls `f` and returns the message of the std::invalid_argument it throws;
// fails the test if it throws anything else or nothing.
template<typename F>
std::string invalidArgumentMessage(F && f)
{
  try
  {
    f();
  }
  catch(const std::invalid_argument & e)
  {
    return e.what();
  }
  catch(const std::exception & e)
  {
    ADD_FAILURE() << "Expected std::invalid_argument, got another exception: " << e.what();
    return {};
  }
  ADD_FAILURE() << "Expected std::invalid_argument, nothing was thrown";
  return {};
}

} // namespace

TEST_F(JointNamesMcRtc, RobotQueryReturnsTheControllerRobotReferenceJointOrder)
{
  const auto & robot = controller_->underlying().controller().robot();

  const auto names = controller_->robotJointNames(robot.name());

  EXPECT_EQ(names, robot.refJointOrder());
  EXPECT_EQ(names, jvrc1ModuleOrder());
  EXPECT_FALSE(names.empty());
}

TEST_F(JointNamesMcRtc, ModuleQueryReturnsTheModuleReferenceJointOrderByName)
{
  const auto names = controller_->moduleJointNames("JVRC1");

  EXPECT_EQ(names, jvrc1ModuleOrder());
  EXPECT_FALSE(names.empty());
}

TEST_F(JointNamesMcRtc, UnknownRobotThrowsInvalidArgumentNamingIt)
{
  const auto message = invalidArgumentMessage([] { controller_->robotJointNames("no_such_robot"); });

  EXPECT_NE(message.find("Unknown robot 'no_such_robot'"), std::string::npos) << message;
}

TEST_F(JointNamesMcRtc, UnknownModuleThrowsInvalidArgumentNamingIt)
{
  const auto message = invalidArgumentMessage([] { controller_->moduleJointNames("NoSuchModule"); });

  EXPECT_NE(message.find("Unknown robot module 'NoSuchModule'"), std::string::npos) << message;
}

TEST_F(JointNamesMcRtc, ModuleNameIsNotARobotName)
{
  // "JVRC1" is a module name; the controller's robot built from it is named
  // differently, so robotJointNames() must not resolve it as a module.
  const auto & robot = controller_->underlying().controller().robot();
  if(robot.name() == "JVRC1")
  {
    GTEST_SKIP() << "Robot and module share the name JVRC1";
  }

  const auto message = invalidArgumentMessage([] { controller_->robotJointNames("JVRC1"); });

  EXPECT_NE(message.find("Unknown robot 'JVRC1'"), std::string::npos) << message;
}

TEST_F(JointNamesMcRtc, RobotNameIsNotAModuleName)
{
  // The controller's robot name is not a module name, so moduleJointNames()
  // must not resolve it as a robot.
  const auto & robot = controller_->underlying().controller().robot();
  if(robot.name() == "JVRC1")
  {
    GTEST_SKIP() << "Robot and module share the name JVRC1";
  }

  const auto message = invalidArgumentMessage([&] { controller_->moduleJointNames(robot.name()); });

  EXPECT_NE(message.find("Unknown robot module '" + robot.name() + "'"), std::string::npos) << message;
}
