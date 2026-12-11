from mc_rtc import mc_control, mc_tasks


class EndEffector(mc_control.MCPythonController):

    def __init__(self, robots, dt):
        super().__init__(robots, dt)
        self._config = None
        self._tasks = []
        self.solver().addConstraintSet(self.dynamicsConstraint)
        self.solver().addConstraintSet(self.kinematicsConstraint)
        self.solver().addConstraintSet(self.contactConstraint)
        self.solver().addConstraintSet(self.selfCollisionConstraint)
        self.solver().addConstraintSet(self.compoundJointConstraint)
        self.solver().addTask(self.postureTask)
        robot = self.robot()
        for left, right in (("LFullSole", "RFullSole"), ("LeftFoot", "RightFoot")):
            if robot.hasSurface(left) and robot.hasSurface(right):
                self.addContact(robot.name(), self.env().name(), left, "AllGround")
                self.addContact(robot.name(), self.env().name(), right, "AllGround")
                break
        body = "RARM_LINK7" if robot.hasBody("RARM_LINK7") else "r_wrist"
        if not robot.hasBody(body):
            raise RuntimeError("EndEffector sample cannot find an end-effector body")
        self.efTask = mc_tasks.EndEffectorTask(body, self.robots(), 0, 5.0, 200.0)
        self.solver().addTask(self.efTask)
        if len(robot.q()) > 1:
            self.comTask = mc_tasks.CoMTask(self.robots(), 0)
            self.solver().addTask(self.comTask)

    def configure(self, config):
        self._config = config

    def reset_callback(self, reset_data):
        self.efTask.reset()
        if hasattr(self, "comTask"):
            self.comTask.reset()
        if self._config is not None and self._config.has(self.robot().name()):
            for task in self._config(self.robot().name())("tasks", []):
                loaded = mc_tasks.loadMetaTask(self.solver(), task)
                self._tasks.append(loaded)
                self.solver().addTask(loaded)

    def run_callback(self):
        return True
