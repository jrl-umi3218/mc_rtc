from pathlib import Path

import mc_control
import mc_rtc
import sva


class AdmittanceSample(mc_control.fsm.Controller):
    def __init__(self, robots, dt, config):
        package_config = mc_rtc.Configuration()
        package_config.load(str(Path(__file__).with_name("AdmittanceSample.yaml")))
        super().__init__(robots, dt, package_config)
        self.addAnchorFrameCallback(
            "KinematicAnchorFrame::{}".format(self.robot().name()),
            lambda robot: sva.interpolate(
                robot.surfacePose("LeftFoot"), robot.surfacePose("RightFoot"), 0.5
            ),
        )


from .update_wall import UpdateWall

__all__ = ["AdmittanceSample", "UpdateWall"]
