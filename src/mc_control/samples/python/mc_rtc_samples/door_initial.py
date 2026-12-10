import mc_control


class Door_Initial(mc_control.fsm.PythonState):
    def __init__(self):
        super().__init__()
        self.open_door = False

    def configure(self, config):
        pass

    def start(self, ctl):
        ctl.gui().addButton([], "Open door", self.open_door_callback)

    def open_door_callback(self):
        self.open_door = True

    def run(self, ctl):
        if self.open_door:
            self.output("OpenDoor")
            return True
        return False

    def teardown(self, ctl):
        ctl.gui().removeElement([], "Open door")
