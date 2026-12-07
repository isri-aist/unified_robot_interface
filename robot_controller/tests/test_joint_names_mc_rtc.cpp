#include <robot_controller/mc_rtc/ControllerMcRtc.h>

#include <mc_rbdyn/RobotLoader.h>

#include <gtest/gtest.h>

#include <memory>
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
