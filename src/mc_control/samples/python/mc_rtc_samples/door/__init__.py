from pathlib import Path

import mc_control
import mc_rtc


class DoorSample(mc_control.fsm.Controller):
    def __init__(self, robots, dt, config):
        package_config = mc_rtc.Configuration()
        package_config.load(str(Path(__file__).with_name("DoorSample.yaml")))
        super().__init__(robots, dt, package_config)


from .door_initial import Door_Initial

__all__ = ["DoorSample", "Door_Initial"]
