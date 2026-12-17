from mc_rtc import mc_control
from mc_rtc import mc_rtc


class TestPythonState(mc_control.fsm.PythonState):

    def __init__(self):
        super().__init__()
        self.iter = 0
        self.config = mc_rtc.Configuration()

    def configure(self, config):
        self.config.load(config)

    def start(self, ctl):
        self.value = self.config("value", 0)
        self.output(f"Value={self.value}")

    def run(self, ctl):
        return True

    def teardown(self, ctl):
        pass
