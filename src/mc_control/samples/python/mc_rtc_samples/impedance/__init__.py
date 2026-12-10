from mc_rtc import mc_control, mc_tasks


class Impedance(mc_control.MCPythonController):

    def __init__(self, robots, dt):
        super().__init__(robots, dt)
        self.solver().addConstraintSet(self.kinematicsConstraint)
        self.solver().addConstraintSet(self.contactConstraint)
        self.solver().addConstraintSet(self.selfCollisionConstraint)
        self.solver().addConstraintSet(self.compoundJointConstraint)
        self.solver().addTask(self.postureTask)
        self.postureTask.stiffness(1.0)
        self.postureTask.weight(1.0)
        if not self.robot().hasSurface("LeftGripper"):
            raise RuntimeError("The Impedance sample requires a LeftGripper surface")
        self.impedanceTask = mc_tasks.ImpedanceTask(
            "LeftGripper", self.robots(), 0, 100.0
        )

    def reset_callback(self, reset_data):
        self.impedanceTask.reset()
        self.solver().addTask(self.impedanceTask)

    def run_callback(self):
        return True
