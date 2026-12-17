#pragma once

#include <mc_rtc/logging.h>
#include <nanobind/nanobind.h>

#include <filesystem>
#include <stdexcept>
#include <string>

namespace nb = nanobind;

namespace nanobind::detail
{
void nb_module_exec(const char * name, PyObject * module);
}

namespace mc_control::python
{

namespace detail
{

inline void initialize_domain()
{ nanobind::detail::nb_module_exec(nullptr, nullptr); }

inline std::string object_string(PyObject * object)
{
  if(!object) { return {}; }
  auto string = PyObject_Str(object);
  if(!string) { return {}; }
  const char * value = PyUnicode_AsUTF8(string);
  std::string result = value ? value : "";
  Py_DECREF(string);
  return result;
}

inline std::string python_error_string(const nb::python_error & error)
{
  std::string result = "Python import failed";
  auto type_string = object_string(error.type().ptr());
  auto value_string = object_string(error.value().ptr());
  if(!type_string.empty())
  {
    result = type_string;
    if(!value_string.empty()) { result += ": " + value_string; }
  }
  else if(!value_string.empty()) { result = value_string; }
  return result;
}

inline std::string python_path()
{
  auto sys = nb::module_::import_("sys");
  return object_string(sys.attr("path").ptr());
}

inline void prepend_path(const char * path)
{
  if(path && *path && std::filesystem::exists(path))
  {
    auto sys = nb::module_::import_("sys");
    sys.attr("path").attr("insert")(0, path);
  }
}

} // namespace detail

inline nb::object import_module(const char * module_name, const char * install_path)
{
  std::string python_path_error;
  try
  {
    return nb::module_::import_(module_name);
  }
  catch(const nb::python_error & error)
  {
    python_path_error = detail::python_error_string(error);
  }

  detail::prepend_path(install_path);
  try
  {
    return nb::module_::import_(module_name);
  }
  catch(const nb::python_error & error)
  {
    auto install_path_error = detail::python_error_string(error);
    auto path = detail::python_path();
    mc_rtc::log::error("[nanobind] failed to import '{}' from PYTHONPATH ({}) or MC_RTC_PYTHON_INSTALL_DIR ({})",
                       module_name, python_path_error, install_path_error);
    mc_rtc::log::error("[nanobind] Python sys.path: {}", path);
    throw std::runtime_error("Unable to import Python module '" + std::string(module_name) + "'");
  }
}

} // namespace mc_control::python
