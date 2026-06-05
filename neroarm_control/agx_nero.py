import time


class Nero:
    def __init__(self, channel="can0"):
        from pyAgxArm import AgxArmFactory, ArmModel, NeroFW, create_agx_arm_config

        cfg = create_agx_arm_config(
            robot=ArmModel.NERO,
            firmeware_version=NeroFW.V111,
            channel=channel,
        )
        self.robot = AgxArmFactory.create_arm(cfg)

    def connect(self):
        self.robot.connect()
        time.sleep(0.5)

    def disconnect(self):
        self.robot.disconnect()

    def enable(self, joint_index=255):
        return self.robot.enable(joint_index)

    def disable(self, joint_index=255):
        return self.robot.disable(joint_index)

    def set_speed_percent(self, percent=30):
        return self.robot.set_speed_percent(percent)

    def get_joint_angles(self):
        return self.robot.get_joint_angles()

    def move_j(self, joints):
        return self.robot.move_j(joints)


def unwrap_sdk_value(ret):
    if ret is None:
        return None
    return ret.msg if hasattr(ret, "msg") else ret
