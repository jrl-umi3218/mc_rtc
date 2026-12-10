import mc_tasks
import mc_control
import sva


class CoM(mc_control.MCPythonController):
    def __init__(self, robots, dt):
        super().__init__(robots, dt)
        self.solver().addConstraintSet(self.contactConstraint)
        self.solver().addConstraintSet(self.selfCollisionConstraint)
        self.solver().addConstraintSet(self.compoundJointConstraint)
        self.solver().addTask(self.postureTask)
        self.postureTask.stiffness(1.0)
        self.postureTask.weight(1.0)
        self.comTask = mc_tasks.CoMTask(self.robots(), 0)
        self.comTask.weight(1000.0)

    def reset_callback(self, reset_data):
        self.comTask.reset()
        self.solver().addTask(self.comTask)
        self.solver().addConstraintSet(self.dynamicsConstraint)
        robot = self.robot()
        if robot.hasSurface("LFullSole") and robot.hasSurface("RFullSole"):
            surfaces = ("LFullSole", "RFullSole")
        elif robot.hasSurface("LeftFoot") and robot.hasSurface("RightFoot"):
            surfaces = ("LeftFoot", "RightFoot")
        elif robot.hasSurface("MobileBase"):
            surfaces = ("MobileBase",)
        else:
            raise RuntimeError(
                "CoM sample does not support robot {}".format(robot.name())
            )
        anchor = "KinematicAnchorFrame::{}".format(robot.name())
        if len(surfaces) == 2:
            self.addAnchorFrameCallback(
                anchor,
                lambda r: sva.interpolate(
                    r.surfacePose(surfaces[0]), r.surfacePose(surfaces[1]), 0.5
                ),
            )
        else:
            self.addAnchorFrameCallback(anchor, lambda r: r.surfacePose(surfaces[0]))
        for surface in surfaces:
            self.addContact(robot.name(), self.env().name(), surface, "AllGround")

    def run_callback(self):
        return True
