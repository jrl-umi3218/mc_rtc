#include <mc_control/Contact.h>
#include <mc_control/MCController.h>
#include <mc_control/fsm/Controller.h>
#include <mc_control/fsm/PythonState.h>
#include <mc_control/mc_python_controller.h>
#include <mc_observers/ObserverPipeline.h>
#include <mc_solver/CompoundJointConstraint.h>
#include <mc_solver/ContactConstraint.h>
#include <mc_solver/DistanceConstraint.h>
#include <mc_solver/DynamicsConstraint.h>
#include <mc_solver/KinematicsConstraint.h>
#include <mc_tasks/PostureTask.h>
#include <mc_rtc_python/mc_control/mc_control_module.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <stdexcept>
#include <utility>

namespace nb = nanobind;
using namespace nb::literals;

namespace
{

struct PythonCallback
{
  explicit PythonCallback(nb::object callback) : callback(std::move(callback)) {}

  ~PythonCallback()
  {
    if(nb::is_alive())
    {
      nb::gil_scoped_acquire gil;
      callback = {};
    }
    else
    {
      callback.release();
    }
  }

  nb::object callback;
};

void bind_observer_pipeline(nb::module_ & m)
{
  nb::class_<mc_observers::ObserverPipeline>(m, "ObserverPipeline")
      .def("success", &mc_observers::ObserverPipeline::success)
      .def("run", &mc_observers::ObserverPipeline::run)
      .def("name", &mc_observers::ObserverPipeline::name)
      .def("desc", &mc_observers::ObserverPipeline::desc)
      .def("hasObserver", &mc_observers::ObserverPipeline::hasObserver, "name"_a)
      .def("runObservers", nb::overload_cast<>(&mc_observers::ObserverPipeline::runObservers, nb::const_))
      .def("runObservers", nb::overload_cast<bool>(&mc_observers::ObserverPipeline::runObservers), "status"_a);
}

void bind_reset_data(nb::module_ & m)
{
  nb::class_<mc_control::ControllerResetData>(m, "ControllerResetData")
      .def_prop_ro("q", [](const mc_control::ControllerResetData & data) { return data.q; });
}

void bind_mc_controller(nb::module_ & m)
{
  bind_observer_pipeline(m);
  nb::class_<mc_control::MCController> controller(m, "MCController");
  controller.def("run", static_cast<bool (mc_control::MCController::*)()>(&mc_control::MCController::run))
      .def("reset", &mc_control::MCController::reset)
      .def("robots", nb::overload_cast<>(&mc_control::MCController::robots), nb::rv_policy::reference_internal)
      .def("robot", nb::overload_cast<>(&mc_control::MCController::robot), nb::rv_policy::reference_internal)
      .def("robot", nb::overload_cast<const std::string &>(&mc_control::MCController::robot), "name"_a,
           nb::rv_policy::reference_internal)
      .def("env", nb::overload_cast<>(&mc_control::MCController::env), nb::rv_policy::reference_internal)
      .def("realRobots", nb::overload_cast<>(&mc_control::MCController::realRobots), nb::rv_policy::reference_internal)
      .def("solver", nb::overload_cast<>(&mc_control::MCController::solver), nb::rv_policy::reference_internal)
      .def_prop_ro(
          "dynamicsConstraint", [](mc_control::MCController & self) -> mc_solver::DynamicsConstraint &
          { return *self.dynamicsConstraint; }, nb::rv_policy::reference_internal)
      .def_prop_ro(
          "contactConstraint", [](mc_control::MCController & self) -> mc_solver::ContactConstraint &
          { return *self.contactConstraint; }, nb::rv_policy::reference_internal)
      .def_prop_ro(
          "kinematicsConstraint", [](mc_control::MCController & self) -> mc_solver::KinematicsConstraint &
          { return *self.kinematicsConstraint; }, nb::rv_policy::reference_internal)
      .def_prop_ro(
          "selfCollisionConstraint", [](mc_control::MCController & self) -> mc_solver::DistanceConstraint &
          { return *self.selfCollisionConstraint; }, nb::rv_policy::reference_internal)
      .def_prop_ro(
          "compoundJointConstraint", [](mc_control::MCController & self) -> mc_solver::CompoundJointConstraint &
          { return *self.compoundJointConstraint; }, nb::rv_policy::reference_internal)
      .def_prop_ro(
          "postureTask", [](mc_control::MCController & self) -> mc_tasks::PostureTask & { return *self.postureTask; },
          nb::rv_policy::reference_internal)
      .def("logger", &mc_control::MCController::logger, nb::rv_policy::reference_internal)
      .def("gui", &mc_control::MCController::gui)
      .def("datastore", nb::overload_cast<>(&mc_control::MCController::datastore), nb::rv_policy::reference_internal)
      .def("hasRobot", &mc_control::MCController::hasRobot, "name"_a)
      .def("supported_robots",
           [](const mc_control::MCController & self)
           {
             std::vector<std::string> result;
             self.supported_robots(result);
             return result;
           })
      .def("hasObserverPipeline",
           static_cast<bool (mc_control::MCController::*)(const std::string &) const>(
               &mc_control::MCController::hasObserverPipeline),
           "name"_a)
      .def("observerPipeline", nb::overload_cast<>(&mc_control::MCController::observerPipeline),
           nb::rv_policy::reference_internal)
      .def("observerPipeline", nb::overload_cast<const std::string &>(&mc_control::MCController::observerPipeline),
           "name"_a, nb::rv_policy::reference_internal)
      .def(
          "observerPipelines",
          [](mc_control::MCController & self)
          {
            std::vector<mc_observers::ObserverPipeline *> result;
            for(auto & pipeline : self.observerPipelines()) { result.emplace_back(&pipeline); }
            return result;
          },
          nb::rv_policy::reference_internal)
      .def(
          "addContact",
          [](mc_control::MCController & self, const std::string & r1, const std::string & r2, const std::string & s1,
             const std::string & s2, double friction = mc_rbdyn::Contact::defaultFriction)
          { self.addContact(mc_control::Contact(r1, r2, s1, s2, friction)); },
          "r1"_a, "r2"_a, "r1Surface"_a, "r2Surface"_a, "friction"_a = mc_rbdyn::Contact::defaultFriction)
      .def(
          "removeContact",
          [](mc_control::MCController & self, const std::string & r1, const std::string & r2, const std::string & s1,
             const std::string & s2) { self.removeContact(mc_control::Contact(r1, r2, s1, s2)); },
          "r1"_a, "r2"_a, "r1Surface"_a, "r2Surface"_a)
      .def_prop_ro("timeStep", [](const mc_control::MCController & self) { return self.timeStep; });
  controller
      .def(
          "addAnchorFrameCallback",
          [](mc_control::MCController & self, const std::string & name, nb::object callback)
          {
            auto callback_holder = std::make_shared<PythonCallback>(std::move(callback));
            self.datastore().make_call(name,
                                       [callback_holder](const mc_rbdyn::Robot & robot)
                                       {
                                         nb::gil_scoped_acquire gil;
                                         return nb::cast<sva::PTransformd>(
                                             callback_holder->callback(nb::cast(&robot, nb::rv_policy::reference)));
                                       });
          },
          "name"_a, "callback"_a)
      .def(
          "removeAnchorFrameCallback",
          [](mc_control::MCController & self, const std::string & name) { self.datastore().remove(name); }, "name"_a);
}

void bind_python_controller(nb::module_ & m)
{
  nb::class_<mc_control::MCPythonController, mc_control::MCController> controller(m, "MCPythonController");
  controller.def(
      "__init__",
      [](mc_control::MCPythonController * self, const std::vector<std::shared_ptr<mc_rbdyn::RobotModule>> & robots,
         double dt)
      {
        new(self) mc_control::MCPythonController(robots, dt);
        nb::object owner = nb::find(*self);
        self->run_callback = [owner]()
        {
          nb::gil_scoped_acquire gil;
          return nb::cast<bool>(owner.attr("run_callback")());
        };
        if(nb::hasattr(owner, "reset_callback"))
        {
          self->reset_callback = [owner](const mc_control::ControllerResetData & data)
          {
            nb::gil_scoped_acquire gil;
            owner.attr("reset_callback")(nb::cast(&data, nb::rv_policy::reference));
          };
        }
        self->handle_python_error = [owner]()
        {
          nb::gil_scoped_acquire gil;
          return nb::hasattr(owner, "handle_python_error") && nb::cast<bool>(owner.attr("handle_python_error")());
        };
      },
      "robots"_a, "dt"_a);
}

void bind_python_state(nb::module_ & m)
{
  nb::class_<mc_control::fsm::PythonState> state(m, "PythonState");
  state
      .def("__init__",
           [](mc_control::fsm::PythonState * self)
           {
             new(self) mc_control::fsm::PythonState();
             nb::object owner = nb::find(*self);
             if(nb::hasattr(owner, "configure"))
             {
               self->configure_ = [owner](const mc_rtc::Configuration & config)
               {
                 nb::gil_scoped_acquire gil;
                 owner.attr("configure")(nb::cast(&config, nb::rv_policy::reference));
               };
             }
             if(nb::hasattr(owner, "start"))
             {
               self->start_ = [owner](mc_control::fsm::Controller & controller)
               {
                 nb::gil_scoped_acquire gil;
                 owner.attr("start")(nb::cast(&controller, nb::rv_policy::reference));
               };
             }
             if(nb::hasattr(owner, "run"))
             {
               self->run_ = [owner](mc_control::fsm::Controller & controller)
               {
                 nb::gil_scoped_acquire gil;
                 return nb::cast<bool>(owner.attr("run")(nb::cast(&controller, nb::rv_policy::reference)));
               };
             }
             if(nb::hasattr(owner, "teardown"))
             {
               self->teardown_ = [owner](mc_control::fsm::Controller & controller)
               {
                 nb::gil_scoped_acquire gil;
                 owner.attr("teardown")(nb::cast(&controller, nb::rv_policy::reference));
               };
             }
             if(nb::hasattr(owner, "stop"))
             {
               self->stop_ = [owner](mc_control::fsm::Controller & controller)
               {
                 nb::gil_scoped_acquire gil;
                 owner.attr("stop")(nb::cast(&controller, nb::rv_policy::reference));
               };
             }
             self->handle_python_error = [owner]()
             {
               nb::gil_scoped_acquire gil;
               return nb::hasattr(owner, "handle_python_error") && nb::cast<bool>(owner.attr("handle_python_error")());
             };
           })
      .def("output", [](mc_control::fsm::PythonState & self, const std::string & value) { self.output(value); });
}

} // namespace

namespace mc_rtc_python
{

void bind_controller(nb::module_ & m)
{
  bind_reset_data(m);
  bind_mc_controller(m);
  bind_python_controller(m);
}

void bind_fsm(nb::module_ & m)
{
  nb::module_ fsm = m.def_submodule("fsm", "mc_control FSM bindings");
  nb::class_<mc_control::fsm::Controller, mc_control::MCController> controller(fsm, "Controller");
  controller.def(
      "__init__",
      [](mc_control::fsm::Controller * self, const std::vector<std::shared_ptr<mc_rbdyn::RobotModule>> & robots,
         double dt, const mc_rtc::Configuration & config)
      {
        if(robots.empty()) { throw std::invalid_argument("mc_control.fsm.Controller requires one robot"); }
        new(self) mc_control::fsm::Controller(robots.front(), dt, config);
      },
      "robots"_a, "dt"_a, "config"_a);
  bind_python_state(fsm);
}

} // namespace mc_rtc_python
