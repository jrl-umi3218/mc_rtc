from pathlib import Path

import sva

from mc_rtc import mc_control, mc_rtc

from .update_forces import UpdateForces


class ExternalForces(mc_control.fsm.Controller):

    def __init__(self, robots, dt, config):
        package_config = mc_rtc.Configuration()
        package_config.load(str(Path(__file__).with_name("ExternalForces.yaml")))
        super().__init__(robots, dt, package_config)
        self.addAnchorFrameCallback(
            f"KinematicAnchorFrame::{self.robot().name()}",
            lambda robot: sva.interpolate(
                robot.surfacePose("LeftFoot"), robot.surfacePose("RightFoot"), 0.5
            ),
        )


__all__ = ["ExternalForces", "UpdateForces"]
