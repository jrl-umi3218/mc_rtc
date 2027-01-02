/*
 * Copyright 2015-2026 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#ifdef BOOST_TEST_MAIN
#  undef BOOST_TEST_MAIN
#endif
#include <mc_control/api.h>
#include <mc_control/mc_controller.h>
#include <mc_rtc/logging.h>

#include <boost/test/unit_test.hpp>

namespace mc_control
{

/** The main robot is loaded under another name than its module's (MainRobot: {name: renamed_jvrc}) and its
 * configuration is loaded with the module name (the default): robot_config(<module name>) must find the robot by its
 * module */
struct MC_CONTROL_DLLAPI TestRobotRenameController : public MCController
{
public:
  TestRobotRenameController(mc_rbdyn::RobotModulePtr rm,
                            double dt,
                            const mc_rtc::Configuration & config,
                            Backend backend)
  : MCController(rm, dt, config, backend)
  {
    BOOST_REQUIRE_EQUAL(robot().name(), "renamed_jvrc");
    BOOST_REQUIRE_EQUAL(robot().module().name, "jvrc1");
    BOOST_REQUIRE(!hasRobot("jvrc1"));
    qpsolver->addConstraintSet(contactConstraint);
    qpsolver->addConstraintSet(kinematicsConstraint);
    qpsolver->addTask(postureTask.get());
    qpsolver->setContacts({});
    check_config();
    mc_rtc::log::success("Created TestRobotRenameController");
  }

  void check_setting(const mc_rtc::Configuration & config)
  {
    BOOST_REQUIRE(config.has("MagicSetting"));
    double setting = config("MagicSetting");
    BOOST_REQUIRE(std::fabs(setting - 42.42) < 1e-6);
  }

  void check_config()
  {
    check_setting(robot_config(robot()));
    check_setting(robot_config("jvrc1"));
    BOOST_REQUIRE(config_.has("robots"));
    BOOST_REQUIRE(config_("robots").has("jvrc1"));
    check_setting(config_("robots")("jvrc1"));
    BOOST_CHECK_THROW(robot_config("no_such_robot"), std::runtime_error);
  }
};

} // namespace mc_control

using Controller = mc_control::TestRobotRenameController;
using Backend = mc_control::MCController::Backend;
MULTI_CONTROLLERS_CONSTRUCTOR("TestRobotRenameController",
                              Controller(rm, dt, config, Backend::Tasks),
                              "TestRobotRenameController_TVM",
                              Controller(rm, dt, config, Backend::TVM))
