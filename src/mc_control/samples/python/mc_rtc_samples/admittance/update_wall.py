import mc_control
import mc_rtc
import numpy as np
import sva


class UpdateWall(mc_control.fsm.PythonState):
    def __init__(self):
        super().__init__()
        self.config = mc_rtc.Configuration()

    def configure(self, config):
        self.config.load(config)

    def start(self, ctl):
        if not self.config.has("body"):
            raise RuntimeError('[UpdateWall] Missing required configuration for "body"')
        if not self.config.has("moveRobot"):
            raise RuntimeError(
                '[UpdateWall] Missing required configuration for "moveRobot"'
            )

        robot_name = self.config("robot", ctl.robot().name())
        body_name = self.config.get_str("body")
        move_robot_name = self.config.get_str("moveRobot")
        if not ctl.realRobots().hasRobot(robot_name):
            raise RuntimeError("[UpdateWall] No robot named {}".format(robot_name))
        real_robot = ctl.realRobots().robot(robot_name)
        if not real_robot.hasBody(body_name):
            raise RuntimeError(
                "[UpdateWall] No body named {} in robot {}".format(
                    body_name, robot_name
                )
            )
        if not ctl.robots().hasRobot(move_robot_name):
            raise RuntimeError("[UpdateWall] No robot named {}".format(move_robot_name))

        body_pose = real_robot.bodyPosW()[real_robot.bodyIndexByName(body_name)]
        target_pose = ctl.robot(move_robot_name).posW
        translation = np.array(target_pose.translation(), copy=True)
        translation[0] = body_pose.translation()[0]
        ctl.robot(move_robot_name).posW = sva.PTransformd(
            target_pose.rotation(), translation
        )

    def run(self, ctl):
        self.output("OK")
        return True

    def teardown(self, ctl):
        pass
