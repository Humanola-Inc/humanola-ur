from __future__ import annotations

import argparse

import numpy as np
import numpy.typing as npt
from humanola import constants, dataset, robo
from native import Follower, UrFollowerNotSim, UrFollowerSim

DEFAULT_TOPIC = "ctl/ur-leader"

RUNTIME = None

ARM_FIELDS = [
    dataset.Field(
        name=f"arm.joint{i + 1}",
        dtype=dataset.AngleType(unit=dataset.AngleUnit.RAD, shape=[1]),
    )
    for i in range(6)
]


def joints_frame(joints: npt.NDArray[np.float64]) -> robo.DataFrame:
    frame = robo.DataFrame()
    for joint in joints:
        frame.attach(dataset.Num(joint))
    return frame


class FollowerAction:
    def __init__(self):
        self.stream = None

    def open(self) -> FollowerAction:
        self.stream = RUNTIME.get_hub().open_data(
            topic="act/arms",
            name="UR Follower Action",
            desc="Records the joint targets sent to the UR follower arm",
            to=[robo.Addr.Dataset],
            fields=ARM_FIELDS,
        )
        return self

    def record(self, joints: npt.NDArray[np.float64]) -> None:
        self.stream.capture(joints_frame(joints).update_tp_us())

    def close_stream(self) -> None:
        self.stream.close()
        self.stream = None


class FollowerCtrl:
    QUERIES: list[robo.Query] = [
        robo.Query(kind=robo.SensorKind.RawDouble, name=f"joint{i + 1}")
        for i in range(6)
    ]

    def __init__(self, arm: Follower):
        self.arm = arm
        self.action = FollowerAction()

    def open(self) -> FollowerCtrl:
        self.action.open()
        return self

    def recv_delta(self, prev: robo.Device, cur: robo.Device) -> None:
        sensors = [cur.get(q) for q in FollowerCtrl.QUERIES]
        if any(s is None for s in sensors):
            return
        joints = np.array([s.as_raw().value for s in sensors])
        self.arm.update(joints)
        self.action.record(joints)

    def close_stream(self) -> None:
        self.action.close_stream()


class FollowerData:
    def __init__(self, arm: Follower):
        self.arm = arm

    def open(self) -> FollowerData:
        return self

    def get_data(self) -> robo.DataFrame:
        return joints_frame(self.arm.get_joints())

    def close_stream(self) -> None:
        pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", action="store_true")
    parser.add_argument("--host", metavar="IP", help="ip of the follower arm")
    parser.add_argument(
        "--topic",
        default=DEFAULT_TOPIC,
        help="topic the leader publishes on, one per leader / follower pair",
    )
    args = parser.parse_args()
    if not args.sim and args.host is None:
        parser.error("--host is required")

    arm: Follower = (UrFollowerSim if args.sim else UrFollowerNotSim)(args.host)
    arm.start()

    channel, runtime = (
        robo.RoboConfig(
            api_url="https://grpc.humanola.com",
            api_key="<YOUR_API_KEY>",
            robo_id="<YOUR_ROBO_ID>",
            name="UR follower",
        )
        .attach_device_subscriber(
            topic=args.topic,
            name="UR follower arm",
            desc="Mirrors the joints of the UR leader arm",
            rate=60,
            v=FollowerCtrl(arm),
        )
        .attach_data(
            topic=constants.SRC_DATA,
            name="UR Follower",
            desc="Records the joint position of the UR follower arm",
            rate=120,
            v=FollowerData(arm),
            fields=ARM_FIELDS,
        )
        .run()
    )
    RUNTIME = runtime
    try:
        runtime.wait_for_interrupt()
    finally:
        arm.close()
