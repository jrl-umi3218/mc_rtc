#include <mc_control/fsm/PythonState.h>
#include <mc_rtc/logging.h>
#include <mc_rtc/mc_rtc_python.h>
#include <nanobind/nanobind.h>

#include <string>
#include <unordered_map>
#include <vector>

namespace nb = nanobind;

namespace
{

#ifndef MC_RTC_PYTHON_BUILD_DIR
#  define MC_RTC_PYTHON_BUILD_DIR ""
#endif
#ifndef MC_RTC_PYTHON_INSTALL_DIR
#  define MC_RTC_PYTHON_INSTALL_DIR ""
#endif

void add_python_path(const char * path)
{
  if(!path || !*path) { return; }
  auto sys = nb::module_::import_("sys");
  sys.attr("path").attr("insert")(0, path);
}

std::unordered_map<mc_control::fsm::State *, nb::object> & owners()
{
  static auto * value = new std::unordered_map<mc_control::fsm::State *, nb::object>;
  return *value;
}

std::pair<std::string, std::string> split_name(const std::string & state_name)
{
  auto dot = state_name.rfind('.');
  if(dot == std::string::npos) { return {"mc_python_states", state_name}; }
  return {state_name.substr(0, dot), state_name.substr(dot + 1)};
}

} // namespace

extern "C"
{

  FSM_STATE_API void MC_RTC_FSM_STATE(std::vector<std::string> & names)
  { names = {"Python"}; }

  FSM_STATE_API void destroy(mc_control::fsm::State * ptr)
  {
    nb::gil_scoped_acquire gil;
    auto * state = static_cast<mc_control::fsm::PythonState *>(ptr);
    state->configure_ = {};
    state->start_ = {};
    state->run_ = {};
    state->teardown_ = {};
    state->stop_ = {};
    state->handle_python_error = {};
  }

  FSM_STATE_API void LOAD_GLOBAL() {}

  FSM_STATE_API mc_control::fsm::State * create(const std::string &, const std::string & state_name)
  {
    try
    {
      mc_rtc::python::Initialize();
      nb::gil_scoped_acquire gil;
      add_python_path(MC_RTC_PYTHON_BUILD_DIR);
      add_python_path(MC_RTC_PYTHON_INSTALL_DIR);
      auto [module_name, class_name] = split_name(state_name);
      auto module = nb::module_::import_(module_name.c_str());
      auto object = module.attr(class_name.c_str())();
      auto * state = static_cast<mc_control::fsm::State *>(nb::cast<mc_control::fsm::PythonState *>(object));
      owners().emplace(state, std::move(object));
      return state;
    }
    catch(const nb::python_error &)
    {
      PyErr_Print();
      mc_rtc::log::error("[nanobind state] failed to create '{}'", state_name);
      return nullptr;
    }
  }

} // extern "C"
