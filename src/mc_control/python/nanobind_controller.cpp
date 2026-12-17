#include <mc_control/fsm/Controller.h>
#include <mc_control/mc_python_controller.h>
#include <mc_rbdyn/RobotModule.h>
#include <mc_rtc/config.h>
#include <mc_rtc/logging.h>
#include <mc_rtc/mc_rtc_python.h>
#include "nanobind_python_path.h"
#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace nb = nanobind;

namespace
{

#ifndef MC_RTC_PYTHON_INSTALL_DIR
#  define MC_RTC_PYTHON_INSTALL_DIR ""
#endif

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
    auto it = owners().find(ptr);
    if(it == owners().end()) { return; }
    auto object = it->second;
    auto mc_control = nb::module_::import_("mc_rtc.mc_control");
    auto fsm_controller = mc_control.attr("fsm").attr("Controller");
    auto builtins = nb::module_::import_("builtins");
    if(!nb::cast<bool>(builtins.attr("isinstance")(object, fsm_controller)))
    {
      auto * controller = static_cast<mc_control::MCPythonController *>(ptr);
      controller->run_callback = {};
      controller->reset_callback = {};
      controller->handle_python_error = {};
    }
    owners().erase(it);
  }

  MC_CONTROL_DLLAPI mc_control::MCController * create(const std::string &,
                                                      const std::string & controller_name,
                                                      const std::shared_ptr<mc_rbdyn::RobotModule> & robot,
                                                      const double & dt,
                                                      const mc_control::Configuration & config)
  {
    try
    {
      mc_rtc::python::Initialize();
      nb::gil_scoped_acquire gil;
      mc_control::python::detail::initialize_domain();
      auto [module_name, class_name] = split_name(controller_name);
      auto module = mc_control::python::import_module(module_name.c_str(), MC_RTC_PYTHON_INSTALL_DIR);
      auto cls = module.attr(class_name.c_str());
      auto robot_object = nb::cast(robot);
      auto mc_rbdyn = nb::module_::import_("mc_rtc.mc_rbdyn");
      auto environment =
          mc_rbdyn.attr("RobotLoader").attr("get_robot_module")("env", mc_rtc::MC_ENV_DESCRIPTION_PATH, "ground");
      auto robots = nb::make_tuple(robot_object, environment);
      auto mc_control = nb::module_::import_("mc_rtc.mc_control");
      auto fsm_controller = mc_control.attr("fsm").attr("Controller");
      auto builtins = nb::module_::import_("builtins");
      const bool is_fsm = nb::cast<bool>(builtins.attr("issubclass")(cls, fsm_controller));
      nb::object object;
      if(is_fsm) { object = cls(robots, dt, nb::cast(&config, nb::rv_policy::reference)); }
      else
      {
        object = cls(robots, dt);
        if(nb::hasattr(object, "configure"))
        {
          object.attr("configure")(nb::cast(config, nb::rv_policy::copy));
        }
      }
      auto * controller =
          is_fsm ? static_cast<mc_control::MCController *>(nb::inst_ptr<mc_control::fsm::Controller>(object))
                 : static_cast<mc_control::MCController *>(nb::inst_ptr<mc_control::MCPythonController>(object));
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
