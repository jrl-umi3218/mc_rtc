import sys

from mc_rtc import mc_control, mc_rbdyn, mc_rtc as mc_rtc_module, mc_tasks

sys.modules.setdefault("mc_control", mc_control)
sys.modules.setdefault("mc_rbdyn", mc_rbdyn)
sys.modules.setdefault("mc_rtc", mc_rtc_module)
sys.modules.setdefault("mc_tasks", mc_tasks)

from .test_python import TestPythonController
from .test_python_state import TestPythonState

__all__ = ["TestPythonController", "TestPythonState"]
