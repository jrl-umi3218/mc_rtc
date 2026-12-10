import mc_control
import sva


class AdmittanceSample(mc_control.fsm.Controller):
    def __init__(self, robots, dt, config):
        super().__init__(robots, dt, config)
        self.addAnchorFrameCallback(
            "KinematicAnchorFrame::{}".format(self.robot().name()),
            lambda robot: sva.interpolate(
                robot.surfacePose("LeftFoot"), robot.surfacePose("RightFoot"), 0.5
            ),
        )
