#include <mc_rtc/gui/Button.h>
#include <mc_rtc/gui/StateBuilder.h>
#include <mc_rtc/log/Logger.h>
#include <mc_rtc_python/mc_rtc_module.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <unordered_map>
#include <vector>

namespace nb = nanobind;
using namespace nb::literals;

namespace
{

struct PythonGuiElement
{
  PythonGuiElement(std::string name, nb::object getter = {}, nb::object setter = {}, nb::object callback = {})
  : name(std::move(name)), getter(std::move(getter)), setter(std::move(setter)), callback(std::move(callback))
  {
  }

  std::string name;
  nb::object getter;
  nb::object setter;
  nb::object callback;
};

std::unordered_map<mc_rtc::Logger *, std::vector<nb::object>> & logger_callbacks()
{
  static auto * callbacks = new std::unordered_map<mc_rtc::Logger *, std::vector<nb::object>>;
  return *callbacks;
}

} // namespace

namespace mc_rtc_python
{

void bind_gui(nb::module_ & m)
{
  nb::module_ gui = m.def_submodule("gui", "GUI bindings");
  nb::class_<PythonGuiElement>(gui, "Element")
      .def_prop_ro("name", [](const PythonGuiElement & element) { return element.name; });

  auto element = [&gui](const char * name, bool callback_only = false)
  {
    gui.def(name,
            [callback_only](const std::string & element_name, nb::args args)
            {
              nb::object getter, setter, callback;
              if(callback_only)
              {
                if(args.size() > 0) { callback = nb::borrow<nb::object>(args[0]); }
              }
              else
              {
                if(args.size() > 0) { getter = nb::borrow<nb::object>(args[0]); }
                if(args.size() > 1) { setter = nb::borrow<nb::object>(args[1]); }
              }
              return PythonGuiElement(element_name, getter, setter, callback);
            });
  };

  element("Label");
  element("ArrayLabel");
  element("Checkbox");
  element("StringInput");
  element("IntegerInput");
  element("NumberInput");
  element("NumberSlider");
  element("ArrayInput");
  element("ComboInput");
  element("DataComboInput");
  element("Point3D");
  element("Rotation");
  element("Transform");
  element("Button", true);
  element("Form", true);
  element("FormCheckbox");
  element("FormIntegerInput");
  element("FormNumberInput");
  element("FormStringInput");
  element("FormNumberArrayInput");
  element("FormComboInput");
  element("FormDataComboInput");

  nb::class_<mc_rtc::gui::StateBuilder>(gui, "StateBuilder")
      .def(nb::init<>())
      .def("addElement", [](mc_rtc::gui::StateBuilder &, const std::vector<std::string> &, nb::args) {})
      .def(
          "addButton",
          [](mc_rtc::gui::StateBuilder & builder, const std::vector<std::string> & category, const std::string & name,
             nb::object callback)
          {
            builder.addElement(category, mc_rtc::gui::Button(name,
                                                             [callback]()
                                                             {
                                                               nb::gil_scoped_acquire gil;
                                                               callback();
                                                             }));
          },
          "category"_a, "name"_a, "callback"_a)
      .def(
          "removeCategory", [](mc_rtc::gui::StateBuilder & builder, const std::vector<std::string> & category)
          { builder.removeCategory(category); }, "category"_a)
      .def(
          "removeElement",
          [](mc_rtc::gui::StateBuilder & builder, const std::vector<std::string> & category, const std::string & name)
          { builder.removeElement(category, name); }, "category"_a, "name"_a)
      .def("hasElement", &mc_rtc::gui::StateBuilder::hasElement, "category"_a, "name"_a);
}

void bind_logger(nb::module_ & m)
{
  nb::enum_<mc_rtc::Logger::Policy>(m, "LogPolicy")
      .value("NON_THREADED", mc_rtc::Logger::Policy::NON_THREADED)
      .value("THREADED", mc_rtc::Logger::Policy::THREADED);
  nb::class_<mc_rtc::Logger>(m, "Logger")
      .def(
          "addLogEntry", [](mc_rtc::Logger & logger, const std::string &, nb::object callback, bool = false)
          { logger_callbacks()[&logger].push_back(std::move(callback)); }, "name"_a, "callback"_a,
          "overwrite"_a = false)
      .def(
          "removeLogEntry",
          [](mc_rtc::Logger & logger, const std::string &)
          {
            auto it = logger_callbacks().find(&logger);
            if(it != logger_callbacks().end() && !it->second.empty()) { it->second.pop_back(); }
          },
          "name"_a);
}

} // namespace mc_rtc_python
