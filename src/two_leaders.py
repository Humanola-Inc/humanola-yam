from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial

from humanola import robo
from leader import LEADER_TOPIC, LeaderDevice
from native import Arm, YamLeaderNotSim, YamSim
from native.startup import check_can, exit_on_errors, start_arms

SIDES = ("left", "right")
LEADER_MOTORS = [1, 2, 3, 4, 5, 6]


def open_arm(channel: str, sim: bool) -> Arm:
    arm: Arm = YamSim(channel) if sim else YamLeaderNotSim(channel)
    arm.start()
    return arm


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Both yam leader arms")
    parser.add_argument("--sim", action="store_true")
    parser.add_argument("--left-channel", default="lead-can-left")
    parser.add_argument("--right-channel", default="lead-can-right")
    args = parser.parse_args()
    channels = {"left": args.left_channel, "right": args.right_channel}

    if not args.sim:
        exit_on_errors([check_can(ch, LEADER_MOTORS) for ch in channels.values()])

    pool = ThreadPoolExecutor(max_workers=len(SIDES))
    makers = {side: partial(open_arm, channels[side], args.sim) for side in SIDES}
    arms = start_arms(makers, pool)

    try:
        config = robo.RoboConfig(
            api_url="https://grpc.humanola.com",
            api_key="<YOUR_API_KEY>",
            robo_id="<YOUR_ROBO_ID>",
            name="Yam leaders",
            db_sock=None,
        )
        for side in SIDES:
            config = config.attach_device(
                topic=f"{LEADER_TOPIC}-{side}",
                name=f"Yam leader arm {side}",
                desc=f"Publishes the joints of the {side} yam leader arm",
                rate=60,
                v=LeaderDevice(arms[side]),
            )
        channel, runtime = config.run()
        runtime.wait_for_interrupt()
    except KeyboardInterrupt:
        pass
    finally:
        list(pool.map(lambda arm: arm.close(), arms.values()))
        pool.shutdown()
