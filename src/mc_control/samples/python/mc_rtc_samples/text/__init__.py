from pathlib import Path

import mc_control
import mc_rtc
import mc_solver
import mc_tasks


class Text(mc_control.MCPythonController):
    def __init__(self, robots, dt):
        super().__init__(robots, dt)
        self._config = None
        self._constraints = []
        self._tasks = []

    def configure(self, config):
        package_config = mc_rtc.Configuration()
        package_config.load(str(Path(__file__).with_name("Text.conf")))
        self._config = package_config("Text")

    def reset_callback(self, reset_data):
        if self._config is None:
            raise RuntimeError("The Text controller configuration was not provided")
        for constraint in self._config("constraints", []):
            loaded = mc_solver.loadConstraintSet(self.solver(), constraint)
            self._constraints.append(loaded)
            self.solver().addConstraintSet(loaded)
        self.postureTask.stiffness(2.0)
        self.postureTask.weight(10.0)
        self.solver().addTask(self.postureTask)
        for task in self._config("tasks", []):
            loaded = mc_tasks.loadMetaTask(self.solver(), task)
            self._tasks.append(loaded)
            self.solver().addTask(loaded)
        robot = self.robot().name()
        environment = self.env().name()
        for contact in self._config("contacts", []):
            self.addContact(
                contact("r1", robot),
                contact("r2", environment),
                contact("r1Surface"),
                contact("r2Surface"),
            )

    def run_callback(self):
        return True
