#include <mc_solver/ConstraintSet.h>
#include <mc_solver/ConstraintSetLoader.h>
#include <iostream>
#include <mc_rtc_python/mc_solver/mc_solver_module.h>
#include <nanobind/nanobind.h>

namespace nb = nanobind;
using namespace nb::literals;

namespace mc_rtc_python
{

void bind_mc_solver_module(nb::module_ & m)
{
  m.doc() = "mc_solver bindings";
  nb::class_<mc_solver::ConstraintSet>(m, "ConstraintSet");
  bind_QPSolver(m);
  bind_KinematicsConstraint(m);
  bind_DynamicsConstraint(m);
  bind_DistanceConstraint(m);
  bind_ContactConstraint(m);
  bind_CompoundJointConstraint(m);
  bind_CoMIncPlaneConstr(m);
  bind_CollisionsConstraint(m);
  bind_BoundedSpeedConstr(m);
  m.def(
      "loadConstraintSet", [](mc_solver::QPSolver & solver, const mc_rtc::Configuration & config)
      { return mc_solver::ConstraintSetLoader::load(solver, config); }, "solver"_a, "config"_a);
}

} // namespace mc_rtc_python
