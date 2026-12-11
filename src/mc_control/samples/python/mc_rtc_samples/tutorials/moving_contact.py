from mc_rtc import mc_control


class TutorialMovingContact(mc_control.MCPythonController):
    def __init__(self, robots, dt):
        super().__init__(robots, dt)
        self.solver().addConstraintSet(self.kinematicsConstraint)
        self.solver().addConstraintSet(self.contactConstraint)
        self.solver().addConstraintSet(self.selfCollisionConstraint)
        self.solver().addConstraintSet(self.compoundJointConstraint)
        self.solver().addTask(self.postureTask)
        self._steps = 0

    def reset_callback(self, reset_data):
        self._steps = 0
        robot = self.robot().name()
        environment = self.env().name()
        self.addContact(robot, environment, "LeftFoot", "AllGround")
        self.addContact(robot, environment, "RightFoot", "AllGround")

    def run_callback(self):
        if self._steps == 0:
            self.removeContact(
                self.robot().name(), self.env().name(), "RightFoot", "AllGround"
            )
        self._steps += 1
        return True
