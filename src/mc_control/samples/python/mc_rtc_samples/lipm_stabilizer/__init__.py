from pathlib import Path

from mc_rtc import mc_control, mc_rtc


class LIPMStabilizer(mc_control.fsm.Controller):

    def __init__(self, robots, dt, config):
        package_config = mc_rtc.Configuration()
        package_config.load(str(Path(__file__).with_name("LIPMStabilizer.yaml")))
        super().__init__(robots, dt, package_config)
