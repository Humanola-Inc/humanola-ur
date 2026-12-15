from __future__ import annotations

import argparse

from humanola import robo
from native import Leader, UrLeaderNotSim, UrLeaderSim

DEFAULT_TOPIC = "ctl/ur-leader"


class LeaderDevice:
    def __init__(self, arm: Leader):
        self.arm = arm

    def open(self) -> LeaderDevice:
        return self

    def get_device(self) -> robo.Device:
        device = robo.Device(kind="ur", name="leader")
        device.timestamp_now()
        for i, joint in enumerate(self.arm.get_joints()):
            device.add_reading(f"joint{i + 1}", robo.RawDoubleState(value=float(joint)))
        return device

    def close_stream(self) -> None:
        pass


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--sim", action="store_true")
    parser.add_argument("--host", metavar="IP", help="ip of the leader arm")
    parser.add_argument(
        "--no-freedrive",
        dest="freedrive",
        action="store_false",
        help="only read the joints, the arm is put in freedrive some other way",
    )
    parser.add_argument(
        "--topic",
        default=DEFAULT_TOPIC,
        help="topic the leader publishes on, one per leader / follower pair",
    )
    args = parser.parse_args()
    if not args.sim and args.host is None:
        parser.error("--host is required")

    arm: Leader = (UrLeaderSim if args.sim else UrLeaderNotSim)(
        args.host, args.freedrive
    )
    arm.start()

    channel, runtime = (
        robo.RoboConfig(
            api_url="https://grpc.humanola.com",
            api_key="<YOUR_API_KEY>",
            robo_id="<YOUR_ROBO_ID>",
            name="UR leader",
        )
        .attach_device(
            topic=args.topic,
            name="UR leader arm",
            desc="Publishes the joints of the UR leader arm",
            rate=60,
            v=LeaderDevice(arm),
        )
        .run()
    )
    try:
        runtime.wait_for_interrupt()
    finally:
        arm.close()
