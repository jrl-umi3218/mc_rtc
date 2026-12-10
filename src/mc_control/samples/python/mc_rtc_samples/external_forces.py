import os
from pathlib import Path

import mc_control
import mc_rtc
import sva


def _python_state_config(config):
    data = config.to_python()

    def replace(value):
        if isinstance(value, str):
            return value.replace(
                "ExternalForces::UpdateForces",
                "Python#mc_rtc_samples.UpdateForces",
            )
        if isinstance(value, list):
            return [replace(item) for item in value]
        if isinstance(value, dict):
            return {key: replace(item) for key, item in value.items()}
        return value

    package_dir = Path(__file__).resolve().parent
    root_dir = package_dir.parents[3]
    lib_dir = package_dir.parents[2]
    candidates = [
        Path(os.environ["MC_RTC_NANOBIND_STATE_PATH"])
        if "MC_RTC_NANOBIND_STATE_PATH" in os.environ
        else None,
        root_dir / "tests/controllers/nanobind_state",
        lib_dir / "mc_controller/fsm/states",
        lib_dir / "mc_controller/mc_rtc/states",
        lib_dir,
    ]
    state_paths = [
        str(path)
        for path in candidates
        if path is not None and (path / "nanobindState.so").exists()
    ]
    if not state_paths:
        raise RuntimeError("Could not locate the nanobind FSM state plugin")
    data = replace(data)
    data["StatesLibraries"] = state_paths + data.get("StatesLibraries", [])
    return mc_rtc.Configuration.from_python(data)


class ExternalForces(mc_control.fsm.Controller):
    def __init__(self, robots, dt, config):
        super().__init__(robots, dt, _python_state_config(config))
        self.addAnchorFrameCallback(
            "KinematicAnchorFrame::{}".format(self.robot().name()),
            lambda robot: sva.interpolate(
                robot.surfacePose("LeftFoot"), robot.surfacePose("RightFoot"), 0.5
            ),
        )
