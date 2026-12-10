import mc_control


class FSM(mc_control.fsm.Controller):
    def __init__(self, robots, dt, config):
        super().__init__(robots, dt, config)
