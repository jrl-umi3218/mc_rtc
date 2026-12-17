from mc_rtc import mc_control


class Posture(mc_control.MCPythonController):

    def __init__(self, robots, dt):
        super().__init__(robots, dt)
        self.solver().addConstraintSet(self.kinematicsConstraint)
        self.solver().addConstraintSet(self.contactConstraint)
        self.solver().addConstraintSet(self.selfCollisionConstraint)
        self.solver().addConstraintSet(self.compoundJointConstraint)
        self.solver().addTask(self.postureTask)
        self.postureTask.stiffness(1.0)

    def run_callback(self):
        return True
