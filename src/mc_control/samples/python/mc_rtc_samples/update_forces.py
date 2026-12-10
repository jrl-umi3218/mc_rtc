import math

import mc_control
import mc_tasks
import numpy as np
import sva


class UpdateForces(mc_control.fsm.PythonState):
    def __init__(self):
        super().__init__()
        self.impedance_tasks = []
        self.stabilizer_task = None
        self.elapsed = 0.0

    def configure(self, config):
        pass

    def start(self, ctl):
        for task in ctl.solver().tasks():
            if isinstance(task, mc_tasks.StabilizerTask):
                self.stabilizer_task = task
            elif isinstance(task, mc_tasks.ImpedanceTask):
                self.impedance_tasks.append(task)

        if self.stabilizer_task is None:
            raise RuntimeError("[UpdateForces] No StabilizerTask found")

        self.elapsed = 0.0
        self.output("OK")

    def run(self, ctl):
        self.elapsed += ctl.timeStep
        target_wrench = sva.ForceVecd(
            np.array(
                [0.0, 0.0, 0.0, 0.0, 0.0, -20.0 * (1.0 - math.cos(0.5 * self.elapsed))],
                dtype=float,
            )
        )
        surface_names = []
        target_wrenches = []
        gains = []
        for task in self.impedance_tasks:
            task.targetWrench = target_wrench
            surface_names.append(task.surface())
            target_wrenches.append(target_wrench)
            gains.append(
                sva.MotionVecd(
                    np.array([0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=float)
                )
            )
        self.stabilizer_task.setExternalWrenches(
            surface_names, target_wrenches, gains
        )
        return False

    def teardown(self, ctl):
        pass
