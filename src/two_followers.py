from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial

import numpy as np
import numpy.typing as npt
from follower import ARM_FIELDS as ONE_ARM_FIELDS
from follower import FollowerCtrl
from leader import LEADER_TOPIC
from humanola import constants, dataset, robo
from i2rt.robots.utils import ArmType
from native import ArmController, ArmState, MujocoSolver
from native.startup import check_can, exit_on_errors, start_arms
from native.zed import HEIGHT, ZedCamera

ZED_SERIAL = 42584553
SIDES = ("left", "right")
FOLLOWER_MOTORS = [1, 2, 3, 4, 5, 6, 7]

RUNTIME = None


def arm_fields(prefix: str) -> list[dataset.Field]:
    return [
        dataset.Field(name=f.name.replace("arm.", f"{prefix}.", 1), dtype=f.dtype)
        for f in ONE_ARM_FIELDS
    ]


ARM_FIELDS = arm_fields("left_arm") + arm_fields("right_arm")


def joints_frame(left: npt.NDArray[np.float64], right: npt.NDArray[np.float64]) -> robo.DataFrame:
    frame = robo.DataFrame()
    for joints in (left, right):
        for joint in joints[:6]:
            frame.attach(dataset.Num(joint))
        gripper = joints[6]
        frame.attach(dataset.Num(gripper * -0.04695))
        frame.attach(dataset.Num(gripper * -0.04695))
        frame.attach(dataset.Num(gripper))
    return frame


def check_camera() -> str | None:
    try:
        camera = ZedCamera(ZED_SERIAL, stereo=True)
        reader = camera.open()
        try:
            frame = reader.get_image()
        finally:
            reader.close_stream()
    except RuntimeError as e:
        return f"camera: {e}"
    if len(frame.raw) != camera.width * HEIGHT * 4:
        return (
            f"ZED {ZED_SERIAL}: frame has {len(frame.raw)} bytes, want {camera.width}x{HEIGHT} BGRA"
        )
    return None


class BothAction:
    def __init__(self, arms: dict[str, ArmController]):
        self.stream = None
        self.targets = {side: arm.get_joints() for side, arm in arms.items()}

    def open(self) -> None:
        if self.stream is None:
            self.stream = RUNTIME.get_hub().open_data(
                topic="act/arms",
                name="Yam Followers Action",
                desc="Records the joint targets sent to both yam follower arms",
                to=[robo.Addr.Dataset],
                fields=ARM_FIELDS,
            )

    def record(self, side: str, joints: npt.NDArray[np.float64]) -> None:
        self.targets[side] = joints
        stream = self.stream
        if stream is not None:
            frame = joints_frame(self.targets["left"], self.targets["right"])
            stream.capture(frame.update_tp_us())

    def close_stream(self) -> None:
        if self.stream is not None:
            self.stream.close()
            self.stream = None


class SideCtrl:
    def __init__(self, side: str, arm: ArmController, action: BothAction):
        self.side = side
        self.arm = arm
        self.action = action

    def open(self) -> SideCtrl:
        self.action.open()
        return self

    def recv_delta(self, prev: robo.Device, cur: robo.Device) -> None:
        sensors = [cur.get(q) for q in FollowerCtrl.QUERIES]
        if any(s is None for s in sensors):
            return
        joints = np.array([s.as_raw().value for s in sensors])
        self.arm.state.set_with_joints(joints)
        self.arm.update()
        self.action.record(self.side, joints)

    def close_stream(self) -> None:
        self.action.close_stream()


class BothData:
    def __init__(self, arms: dict[str, ArmController]):
        self.arms = arms

    def open(self) -> BothData:
        return self

    def get_data(self) -> robo.DataFrame:
        return joints_frame(self.arms["left"].get_joints(), self.arms["right"].get_joints())

    def close_stream(self) -> None:
        pass


def open_arm(channel: str, sim: bool) -> ArmController:
    state = ArmState(joints=np.zeros(7), solver=MujocoSolver(ArmType.YAM.get_xml_path()))
    return ArmController(channel, state=state, sim=sim)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ZED X and both yam follower arms")
    parser.add_argument("--sim", action="store_true")
    parser.add_argument("--left-channel", default="yam-can-left")
    parser.add_argument("--right-channel", default="yam-can-right")
    args = parser.parse_args()
    channels = {"left": args.left_channel, "right": args.right_channel}

    errors = [] if args.sim else [check_can(ch, FOLLOWER_MOTORS) for ch in channels.values()]
    exit_on_errors(errors + [check_camera()])

    pool = ThreadPoolExecutor(max_workers=len(SIDES))
    makers = {side: partial(open_arm, channels[side], args.sim) for side in SIDES}
    arms = start_arms(makers, pool)

    try:
        action = BothAction(arms)
        config = (
            robo.RoboConfig(
                api_url="https://grpc.humanola.com",
                api_key="<YOUR_API_KEY>",
                robo_id="<YOUR_ROBO_ID>",
                name="Yam followers",
            )
            .with_video_codec(robo.VideoCodec.H264)
            .with_bitrate_kbps(10000)
            .with_max_framerate(30.0)
            .attach_image(
                topic="cam/ego",
                v=ZedCamera(ZED_SERIAL, stereo=True),
                width=3840,
                height=HEIGHT,
                rate=30,
                kind=robo.ImageKind.Stereo,
                encoding=robo.ImageEncoding.Argb,
                name="Egocentric Camera",
            )
        )
        for side in SIDES:
            config = config.attach_device_subscriber(
                topic=f"{LEADER_TOPIC}-{side}",
                name=f"Yam follower arm {side}",
                desc=f"Mirrors the joints of the {side} yam leader arm",
                rate=60,
                v=SideCtrl(side, arms[side], action),
            )
        channel, runtime = config.attach_data(
            topic=constants.SRC_DATA,
            name="Yam Followers",
            desc="Records the joint positions of both yam follower arms",
            rate=120,
            v=BothData(arms),
            fields=ARM_FIELDS,
        ).run()
        RUNTIME = runtime
        runtime.wait_for_interrupt()
    except KeyboardInterrupt:
        pass
    finally:
        list(pool.map(ArmController.close, arms.values()))
        pool.shutdown()
