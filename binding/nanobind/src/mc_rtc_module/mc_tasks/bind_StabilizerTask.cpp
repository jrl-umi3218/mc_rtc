#include <mc_tasks/MetaTask.h>
#include <mc_tasks/lipm_stabilizer/StabilizerTask.h>

#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

namespace nb = nanobind;
using namespace nb::literals;

namespace mc_rtc_python
{

void bind_StabilizerTask(nb::module_ & m)
{
  using mc_tasks::lipm_stabilizer::StabilizerTask;
  nb::class_<StabilizerTask, mc_tasks::MetaTask>(m, "StabilizerTask")
      .def("setExternalWrenches", &StabilizerTask::setExternalWrenches, "surfaceNames"_a, "targetWrenches"_a,
           "gains"_a);
}

} // namespace mc_rtc_python
