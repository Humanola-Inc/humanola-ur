import math
import time
from typing import Protocol

import numpy as np
import numpy.typing as npt


class Leader(Protocol):
    def start(self):
        pass

    def get_joints(self) -> npt.NDArray[np.float64]:
        pass

    def close(self):
        pass


class Follower(Protocol):
    def start(self):
        pass

    def update(self, joints: npt.NDArray[np.float64]):
        pass

    def get_joints(self) -> npt.NDArray[np.float64]:
        pass

    def close(self):
        pass


class UrLeaderSim:
    def __init__(self, host: str | None, freedrive: bool = True):
        self.start_time = time.monotonic()

    def start(self):
        pass

    # a slow wave, so there is something to follow
    def get_joints(self) -> npt.NDArray[np.float64]:
        return np.full(6, 0.3 * math.sin(time.monotonic() - self.start_time))

    def close(self):
        pass


class UrLeaderNotSim:
    def __init__(self, host: str, freedrive: bool = True):
        self.host = host
        self.freedrive = freedrive
        self.rtde_c = None

    def start(self):
        # imported here so --sim runs without ur_rtde installed
        from rtde_receive import RTDEReceiveInterface

        self.rtde_r = RTDEReceiveInterface(self.host)
        if self.freedrive:
            from rtde_control import RTDEControlInterface

            # the arm is moved by hand, it stays in freedrive until closed
            self.rtde_c = RTDEControlInterface(self.host)
            self.rtde_c.freedriveMode()

    def get_joints(self) -> npt.NDArray[np.float64]:
        return np.array(self.rtde_r.getActualQ())

    def close(self):
        try:
            if self.rtde_c is not None:
                self.rtde_c.endFreedriveMode()
                self.rtde_c.stopScript()
                self.rtde_c.disconnect()
        finally:
            self.rtde_r.disconnect()


class UrFollowerSim:
    def __init__(self, host: str | None):
        self.joints = np.zeros(6)

    def start(self):
        pass

    def update(self, joints: npt.NDArray[np.float64]):
        self.joints = joints

    def get_joints(self) -> npt.NDArray[np.float64]:
        return self.joints

    def close(self):
        pass


class UrFollowerNotSim:
    # the control loop runs on the robot, the control script keeps servoing to
    # the last target, we only hand it a new one every leader frame (60hz)
    SERVO_TIME = 1 / 60
    SERVO_LOOKAHEAD = 0.1
    SERVO_GAIN = 300
    # rad/s, the servo target is rate limited so a far away leader (e.g. at
    # startup) turns into a slow move instead of a lunge
    MAX_SERVO_SPEED = 1.0

    def __init__(self, host: str):
        self.host = host

    def start(self):
        # imported here so --sim runs without ur_rtde installed
        from rtde_control import RTDEControlInterface
        from rtde_receive import RTDEReceiveInterface

        self.rtde_r = RTDEReceiveInterface(self.host)
        self.rtde_c = RTDEControlInterface(self.host)
        self.cmd = np.array(self.rtde_r.getActualQ())
        self.last_update = time.monotonic()

    def update(self, joints: npt.NDArray[np.float64]):
        now = time.monotonic()
        # capped so the first frame after a pause doesn't get a huge step
        max_step = self.MAX_SERVO_SPEED * min(now - self.last_update, 0.1)
        self.last_update = now
        self.cmd = self.cmd + np.clip(joints - self.cmd, -max_step, max_step)
        try:
            self.rtde_c.servoJ(
                self.cmd.tolist(),
                0,
                0,
                self.SERVO_TIME,
                self.SERVO_LOOKAHEAD,
                self.SERVO_GAIN,
            )
        except RuntimeError:
            # protective / emergency stop, the script is gone and the arm
            # stays put until restarted
            pass

    def get_joints(self) -> npt.NDArray[np.float64]:
        return np.array(self.rtde_r.getActualQ())

    def close(self):
        # the brakes hold the arm where it is, no need to park it
        try:
            self.rtde_c.servoStop()
            self.rtde_c.stopScript()
        finally:
            self.rtde_c.disconnect()
            self.rtde_r.disconnect()
