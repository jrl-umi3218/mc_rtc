import sys

from mc_rtc import mc_control, mc_rbdyn, mc_rtc as mc_rtc_module, mc_solver, mc_tasks

sys.modules.setdefault("mc_control", mc_control)
sys.modules.setdefault("mc_rbdyn", mc_rbdyn)
sys.modules.setdefault("mc_rtc", mc_rtc_module)
sys.modules.setdefault("mc_solver", mc_solver)
sys.modules.setdefault("mc_tasks", mc_tasks)
if not hasattr(mc_rbdyn, "get_robot_module"):
    mc_rbdyn.get_robot_module = mc_rbdyn.RobotLoader.get_robot_module

from .admittance import AdmittanceSample, UpdateWall
from .com import CoM
from .door import DoorSample, Door_Initial
from .end_effector import EndEffector
from .external_forces import ExternalForces, UpdateForces
from .fsm import FSM
from .impedance import Impedance
from .lipm_stabilizer import LIPMStabilizer
from .posture import Posture
from .text import Text

# Compatibility aliases for code that imported the shorter Python names.
Admittance = AdmittanceSample
Door = DoorSample

__all__ = [
    "Admittance",
    "AdmittanceSample",
    "CoM",
    "Door",
    "DoorSample",
    "Door_Initial",
    "EndEffector",
    "ExternalForces",
    "FSM",
    "Impedance",
    "LIPMStabilizer",
    "Posture",
    "Text",
    "UpdateForces",
    "UpdateWall",
]
