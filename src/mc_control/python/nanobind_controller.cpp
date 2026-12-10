#include <mc_control/mc_python_controller.h>
#include <mc_rbdyn/RobotModule.h>
#include <mc_rtc/config.h>
#include <mc_rtc/logging.h>
#include <mc_rtc/mc_rtc_python.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace nb = nanobind;

namespace
{

std::unordered_map<mc_control::MCController *, nb::object> & owners()
{
  static auto * value = new std::unordered_map<mc_control::MCController *, nb::object>;
  return *value;
}

std::pair<std::string, std::string> split_name(const std::string & controller_name)
{
  auto dot = controller_name.find('.');
  if(dot == std::string::npos) { return {"mc_python_controllers", controller_name}; }
  return {controller_name.substr(0, dot), controller_name.substr(dot + 1)};
}

} // namespace

extern "C"
{

  MC_CONTROL_DLLAPI void MC_RTC_CONTROLLER(std::vector<std::string> & names)
  { names = {"Python"}; }

  MC_CONTROL_DLLAPI unsigned int create_args_required()
  { return 5; }

  MC_CONTROL_DLLAPI void destroy(mc_control::MCController * ptr)
  {
    nb::gil_scoped_acquire gil;
    auto * controller = static_cast<mc_control::MCPythonController *>(ptr);
    controller->run_callback = {};
    controller->reset_callback = {};
    controller->handle_python_error = {};
  }

  MC_CONTROL_DLLAPI mc_control::MCController * create(const std::string &,
                                                      const std::string & controller_name,
                                                      const std::shared_ptr<mc_rbdyn::RobotModule> & robot,
                                                      const double & dt,
                                                      const mc_control::Configuration &)
  {
    try
    {
      mc_rtc::python::Initialize();
      nb::gil_scoped_acquire gil;
      auto [module_name, class_name] = split_name(controller_name);
      auto module = nb::module_::import_(module_name.c_str());
      auto cls = module.attr(class_name.c_str());
      auto robot_object = nb::cast(robot);
      auto mc_rbdyn = nb::module_::import_("mc_rbdyn");
      auto environment =
          mc_rbdyn.attr("RobotLoader").attr("get_robot_module")("env", mc_rtc::MC_ENV_DESCRIPTION_PATH, "ground");
      auto robots = nb::make_tuple(robot_object, environment);
      auto object = cls(robots, dt);
      auto * controller = static_cast<mc_control::MCController *>(nb::inst_ptr<mc_control::MCPythonController>(object));
      owners().emplace(controller, std::move(object));
      return controller;
    }
    catch(const std::exception & e)
    {
      mc_rtc::log::error("[nanobind controller] {}", e.what());
      return nullptr;
    }
  }

  MC_CONTROL_DLLAPI void LOAD_GLOBAL() {}

} // extern "C"
