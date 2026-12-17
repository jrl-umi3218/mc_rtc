#include <mc_solver/ConstraintSet.h>
#include <mc_solver/DistanceConstraint.h>

#include <nanobind/nanobind.h>

namespace nb = nanobind;
using namespace nb::literals;

namespace mc_rtc_python
{

void bind_DistanceConstraint(nb::module_ & m)
{
  using mc_solver::DistanceConstraint;
  nb::class_<DistanceConstraint, mc_solver::ConstraintSet>(m, "DistanceConstraint")
      .def(nb::init<const mc_rbdyn::Robots &, unsigned int, unsigned int, double>(), "robots"_a, "r1Index"_a,
           "r2Index"_a, "timeStep"_a)
      .def("addToSolver", &DistanceConstraint::addToSolverImpl, "solver"_a)
      .def("removeFromSolver", &DistanceConstraint::removeFromSolverImpl, "solver"_a);
}

} // namespace mc_rtc_python
